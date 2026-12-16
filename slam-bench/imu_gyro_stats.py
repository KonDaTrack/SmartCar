from pathlib import Path
import math
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

src = Path('/results/newdata/calib_lidar_ins_rgb_20261118_v01_prepared')
ts = get_typestore(Stores.ROS2_HUMBLE)
gn = []
with AnyReader([src], default_typestore=ts) as r:
    for c, t, raw in r.messages():
        if c.topic == '/imu/data':
            m = r.deserialize(raw, c.msgtype)
            a = m.angular_velocity
            gn.append(math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z))
gn.sort()
print('gyro norm p50 %.4f p95 %.4f p99 %.4f max %.4f rad/s'
      % (gn[len(gn) // 2], gn[int(len(gn) * .95)], gn[int(len(gn) * .99)], gn[-1]))
print('fraction > 0.2 rad/s:', sum(1 for g in gn if g > 0.2) / len(gn))
# ring range of first cloud
with AnyReader([src], default_typestore=ts) as r:
    for c, t, raw in r.messages():
        if c.topic == '/lslidar_point_cloud':
            m = r.deserialize(raw, c.msgtype)
            import numpy as np
            names = [f.name for f in m.fields]
            print('fields', names)
            dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'ring', 'time'],
                           'formats': ['<f4'] * 3 + ['<f4', '<u2', '<f4'],
                           'offsets': [f.offset for f in m.fields],
                           'itemsize': m.point_step})
            pts = np.frombuffer(m.data, dtype=dt)
            print('ring min %d max %d unique %d' % (pts['ring'].min(), pts['ring'].max(), len(np.unique(pts['ring']))))
            print('time min %.3f max %.3f' % (pts['time'].min(), pts['time'].max()))
            break
