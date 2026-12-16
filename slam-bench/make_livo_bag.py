#!/usr/bin/env python3
"""Write a ROS1 bag for FAST-LIVO2 from the 2026-11-18 ROS2 bag.

Keeps /lslidar_point_cloud, /imu/data and the colour image, converting each
message to its ROS1 equivalent (ROS1 Header has `seq`). The per-point `time`
field is converted from seconds to microseconds because FAST-LIVO2's velodyne
handler computes curvature = time / 1000 (ms).
"""
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

SRC = Path('/bags-bench/calib_lidar_ins_rgb_20261118_v01')
DST = Path('/results/livo_bag/calib_lidar_ins_rgb_20261118_v01_livo.bag')
DST.parent.mkdir(parents=True, exist_ok=True)
if DST.exists():
    DST.unlink()

R1 = get_typestore(Stores.ROS1_NOETIC)
R2 = get_typestore(Stores.ROS2_HUMBLE)
T = R1.types

FMT = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def header(h):
    return T['std_msgs/msg/Header'](
        seq=0,
        stamp=T['builtin_interfaces/msg/Time'](
            sec=int(h.stamp.sec), nanosec=int(h.stamp.nanosec)),
        frame_id=h.frame_id)


def to_pc2(m):
    names, formats, offsets = [], [], []
    for f in m.fields:
        if f.count != 1:
            continue
        names.append(f.name)
        formats.append(FMT[f.datatype])
        offsets.append(f.offset)
    dt = np.dtype({'names': names, 'formats': formats,
                   'offsets': offsets, 'itemsize': m.point_step})
    pts = np.frombuffer(m.data, dtype=dt).copy()
    if 'time' in pts.dtype.names:
        pts['time'] = pts['time'] * 1e6          # seconds -> microseconds
    fields = [T['sensor_msgs/msg/PointField'](name=f.name, offset=f.offset,
                                              datatype=f.datatype,
                                              count=f.count) for f in m.fields]
    return T['sensor_msgs/msg/PointCloud2'](
        header=header(m.header), height=m.height, width=m.width,
        fields=fields, is_bigendian=m.is_bigendian, point_step=m.point_step,
        row_step=m.row_step,
        data=np.frombuffer(pts.tobytes(), dtype=np.uint8),
        is_dense=m.is_dense)


def to_imu(m):
    def v3(v):
        return T['geometry_msgs/msg/Vector3'](x=v.x, y=v.y, z=v.z)

    def q4(q):
        return T['geometry_msgs/msg/Quaternion'](x=q.x, y=q.y, z=q.z, w=q.w)

    def cov(c):
        return np.array(list(c), dtype=np.float64)

    return T['sensor_msgs/msg/Imu'](
        header=header(m.header),
        orientation=q4(m.orientation),
        orientation_covariance=cov(m.orientation_covariance),
        angular_velocity=v3(m.angular_velocity),
        angular_velocity_covariance=cov(m.angular_velocity_covariance),
        linear_acceleration=v3(m.linear_acceleration),
        linear_acceleration_covariance=cov(m.linear_acceleration_covariance))


def to_image(m):
    return T['sensor_msgs/msg/Image'](
        header=header(m.header), height=m.height, width=m.width,
        encoding=m.encoding, is_bigendian=m.is_bigendian, step=m.step,
        data=np.frombuffer(bytes(m.data), dtype=np.uint8))


CONV = {
    '/lslidar_point_cloud': ('sensor_msgs/msg/PointCloud2', to_pc2),
    '/imu/data': ('sensor_msgs/msg/Imu', to_imu),
    '/camera/camera/color/image_raw': ('sensor_msgs/msg/Image', to_image),
}

counts = {}
LIMIT = int(__import__('os').environ.get('LIVO_LIMIT', '0'))
with AnyReader([SRC], default_typestore=R2) as reader, Writer(DST) as writer:
    conns = {t: writer.add_connection(t, mt, typestore=R1)
             for t, (mt, _) in CONV.items()}
    for i, (conn, timestamp, raw) in enumerate(reader.messages()):
        if conn.topic not in CONV:
            continue
        mt, fn = CONV[conn.topic]
        msg = fn(reader.deserialize(raw, conn.msgtype))
        writer.write(conns[conn.topic], timestamp, R1.serialize_ros1(msg, mt))
        counts[conn.topic] = counts.get(conn.topic, 0) + 1
        if i % 20000 == 0:
            print('  %d messages...' % i, flush=True)
        if LIMIT and sum(counts.values()) >= LIMIT:
            break

print('wrote', DST, counts)
