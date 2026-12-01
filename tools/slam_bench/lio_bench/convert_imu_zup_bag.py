#!/usr/bin/env python3
"""Write a GLIM-ready bag with IMU rotated into base_link (z up).

Keeps /lslidar_point_cloud as-is and /imu/data rotated by diag(1,-1,-1).
"""
import shutil
import sys
from pathlib import Path

from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_typestore

SRC = Path('/results/newdata/calib_lidar_ins_rgb_20261118_v01_prepared')
DST = Path('/results/newdata/calib_lidar_ins_rgb_20261118_v01_zup')

if DST.exists():
    shutil.rmtree(DST)

ts = get_typestore(Stores.ROS2_HUMBLE)
counts = {}
with AnyReader([SRC]) as reader, Writer(
        DST, version=9, storage_plugin=StoragePlugin.MCAP) as writer:
    conn_pc = writer.add_connection(
        '/lslidar_point_cloud', 'sensor_msgs/msg/PointCloud2', typestore=ts)
    conn_imu = writer.add_connection(
        '/imu/data', 'sensor_msgs/msg/Imu', typestore=ts)
    for i, (conn, timestamp, raw) in enumerate(reader.messages()):
        if conn.topic == '/lslidar_point_cloud':
            writer.write(conn_pc, timestamp, raw)
            counts['pc'] = counts.get('pc', 0) + 1
        elif conn.topic == '/imu/data':
            m = reader.deserialize(raw, conn.msgtype)
            m.header.frame_id = 'base_link'
            m.linear_acceleration.y = -m.linear_acceleration.y
            m.linear_acceleration.z = -m.linear_acceleration.z
            m.angular_velocity.y = -m.angular_velocity.y
            m.angular_velocity.z = -m.angular_velocity.z
            ox, oy, oz, ow = (m.orientation.x, m.orientation.y,
                              m.orientation.z, m.orientation.w)
            m.orientation.x = -ox
            m.orientation.y = ow
            m.orientation.z = -oz
            m.orientation.w = oy
            writer.write(conn_imu, timestamp,
                         ts.serialize_cdr(m, 'sensor_msgs/msg/Imu'))
            counts['imu'] = counts.get('imu', 0) + 1
        if i % 20000 == 0:
            print('  %d messages...' % i, flush=True)

meta = DST / 'metadata.yaml'
if meta.exists():
    text = meta.read_text()
    text = text.replace('offered_qos_profiles: []', 'offered_qos_profiles: ""')
    text = text.replace('custom_data: null', 'custom_data: {}')
    meta.write_text(text)

print('wrote', DST, counts)
