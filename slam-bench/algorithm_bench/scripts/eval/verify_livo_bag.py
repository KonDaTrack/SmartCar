from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

p = Path('/results/livo_bag/calib_lidar_ins_rgb_20261118_v01_livo.bag')
ts = get_typestore(Stores.ROS1_NOETIC)
seen = {}
with AnyReader([p], default_typestore=ts) as r:
    for c, t, raw in r.messages():
        if c.topic in seen:
            continue
        m = r.deserialize(raw, c.msgtype)
        seen[c.topic] = True
        if c.topic == '/lslidar_point_cloud':
            print('pc2: frame=%s %dx%d step=%d fields=%s' % (
                m.header.frame_id, m.width, m.height, m.point_step,
                [(f.name, f.offset, f.datatype) for f in m.fields]))
            names = [f.name for f in m.fields]
            fmts = ['<f4'] * 3 + ['<f4', '<u2', '<f4']
            offs = [f.offset for f in m.fields]
            dt = np.dtype({'names': names, 'formats': fmts, 'offsets': offs,
                           'itemsize': m.point_step})
            pts = np.frombuffer(bytes(m.data), dtype=dt)
            print('   time min %.1f max %.1f (expect 0..100000 us)' %
                  (pts['time'].min(), pts['time'].max()))
            print('   ring min %d max %d' % (pts['ring'].min(), pts['ring'].max()))
        elif c.topic == '/imu/data':
            print('imu: frame=%s acc=(%.3f %.3f %.3f) seq=%d' % (
                m.header.frame_id, m.linear_acceleration.x,
                m.linear_acceleration.y, m.linear_acceleration.z, m.header.seq))
        elif c.topic.endswith('image_raw'):
            print('image: frame=%s %dx%d enc=%s step=%d bytes=%d' % (
                m.header.frame_id, m.width, m.height, m.encoding, m.step,
                len(m.data)))
        if len(seen) == 3:
            break
print('topics:', sorted(seen))
