#!/usr/bin/env python3
import sys
from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

src = Path(sys.argv[1])
ts = get_typestore(Stores.ROS2_HUMBLE)
seen = set()
with AnyReader([src], default_typestore=ts) as r:
    for c, t, raw in r.messages():
        if c.topic != '/tf_static':
            continue
        m = r.deserialize(raw, c.msgtype)
        for tr in m.transforms:
            key = (tr.header.frame_id, tr.child_frame_id)
            if key in seen:
                continue
            seen.add(key)
            p = tr.transform.translation
            q = tr.transform.rotation
            print(f'{key[0]} -> {key[1]}  t=({p.x:.3f},{p.y:.3f},{p.z:.3f})  q=({q.x:.3f},{q.y:.3f},{q.z:.3f},{q.w:.3f})')
print('frames:', sorted({x for k in seen for x in k}))
