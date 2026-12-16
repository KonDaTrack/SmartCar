from pathlib import Path
import math
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

src = Path('/results/newdata/calib_lidar_ins_rgb_20261118_v01_prepared')
ts = get_typestore(Stores.ROS2_HUMBLE)
t0 = None
acc = []
gyr = []
with AnyReader([src], default_typestore=ts) as r:
    for c, t, raw in r.messages():
        if c.topic == '/imu/data':
            if t0 is None:
                t0 = t * 1e-9
            m = r.deserialize(raw, c.msgtype)
            acc.append((t * 1e-9 - t0, m.linear_acceleration.x,
                        m.linear_acceleration.y, m.linear_acceleration.z))
            gyr.append((t * 1e-9 - t0, m.angular_velocity.x,
                        m.angular_velocity.y, m.angular_velocity.z))
print('imu samples', len(acc), 'duration', acc[-1][0])
for w in (0, 2, 5, 10, 30, 60):
    a = [x for x in acc if w <= x[0] < w + 2]
    g = [x for x in gyr if w <= x[0] < w + 2]
    if not a:
        continue
    ma = [sum(x[i] for x in a) / len(a) for i in (1, 2, 3)]
    mg = math.sqrt(sum((sum(x[i] for x in g) / len(g)) ** 2 for i in (1, 2, 3)))
    print('t=%3ds acc mean (%.3f %.3f %.3f) |acc|=%.3f gyro mean norm=%.4f rad/s'
          % (w, ma[0], ma[1], ma[2], math.sqrt(sum(x * x for x in ma)), mg))
