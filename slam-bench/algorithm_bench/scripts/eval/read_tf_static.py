from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

src = Path('/bags-bench/calib_lidar_ins_rgb_20261118_v01')
ts = get_typestore(Stores.ROS2_HUMBLE)
with AnyReader([src], default_typestore=ts) as r:
    for c, t, raw in r.messages():
        if c.topic != '/tf_static':
            continue
        m = r.deserialize(raw, c.msgtype)
        for tr in m.transforms:
            print('%s -> %s  t=(%.4f %.4f %.4f) q=(%.4f %.4f %.4f %.4f)' % (
                tr.header.frame_id, tr.child_frame_id,
                tr.transform.translation.x, tr.transform.translation.y,
                tr.transform.translation.z,
                tr.transform.rotation.x, tr.transform.rotation.y,
                tr.transform.rotation.z, tr.transform.rotation.w))
