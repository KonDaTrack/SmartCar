from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
src = Path('/results/newdata/calib_lidar_ins_rgb_20261118_v01_prepared')
ts = get_typestore(Stores.ROS2_HUMBLE)
with AnyReader([src], default_typestore=ts) as r:
    for c, t, raw in r.messages():
        if c.topic == '/lslidar_point_cloud':
            m = r.deserialize(raw, c.msgtype)
            print('lidar frame:', m.header.frame_id,
                  'stamp', m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            print('fields:', [(f.name, f.offset, f.datatype) for f in m.fields])
            print('point_step', m.point_step, 'w', m.width, 'h', m.height,
                  'bigendian', m.is_bigendian)
            break
with AnyReader([src], default_typestore=ts) as r:
    stamps = []
    for c, t, raw in r.messages():
        if c.topic == '/lslidar_point_cloud':
            m = r.deserialize(raw, c.msgtype)
            stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            if len(stamps) == 3:
                break
    print('scan stamps', stamps, 'dt', stamps[1] - stamps[0])
with AnyReader([src], default_typestore=ts) as r:
    for c, t, raw in r.messages():
        if c.topic == '/imu/data':
            m = r.deserialize(raw, c.msgtype)
            print('imu frame:', m.header.frame_id, 'acc',
                  [round(x, 3) for x in (m.linear_acceleration.x,
                                         m.linear_acceleration.y,
                                         m.linear_acceleration.z)])
            break
