from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

src = Path('/bags-bench/calib_lidar_ins_rgb_20261118_v01')
ts = get_typestore(Stores.ROS2_HUMBLE)
t0 = None
rows = {}
with AnyReader([src], default_typestore=ts) as r:
    for c, t, raw in r.messages():
        if c.topic not in ('/camera/camera/color/image_raw',
                           '/camera/camera/color/camera_info',
                           '/lslidar_point_cloud', '/imu/data'):
            continue
        if t0 is None:
            t0 = t * 1e-9
        if c.topic == '/camera/camera/color/camera_info':
            m = r.deserialize(raw, c.msgtype)
            print('camera_info: frame=%s %dx%d model=%s' % (
                m.header.frame_id, m.width, m.height, m.distortion_model))
            print('  K =', [round(x, 4) for x in m.k])
            print('  D =', [round(x, 5) for x in m.d])
            rows.setdefault('info', []).append(t * 1e-9 - t0)
        elif c.topic == '/camera/camera/color/image_raw':
            m = r.deserialize(raw, c.msgtype)
            if 'img' not in rows:
                print('image: frame=%s %dx%d enc=%s step=%d' % (
                    m.header.frame_id, m.width, m.height, m.encoding,
                    m.step))
                rows['img'] = []
            rows['img'].append(t * 1e-9 - t0)
        else:
            rows.setdefault(c.topic, []).append(t * 1e-9 - t0)

for k, v in rows.items():
    v = np.array(v)
    d = np.diff(v)
    print('%-40s n=%5d  t0=%.3f  t1=%.3f  dt_med=%.4f' %
          (k, len(v), v[0], v[-1], np.median(d) if len(d) else 0))
