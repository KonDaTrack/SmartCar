#!/usr/bin/env python3
"""Evaluate FAST-LIO / Point-LIO / DLIO / iG-LIO runs against the RTK reference.

Each run directory under /results/lio_runs/<algo>_<variant> holds odom.tum in
the algorithm's IMU body frame. The pose is moved to base_link with the
0.2 m lever (base origin in imu_link: (0, 0, 0.2)) before the common
Umeyama evaluation used for KISS/GLIM.

Run inside smartcar-slam-bench:
  python3 /ws/tools/slam_bench/eval_lio.py
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import REF_PATH, load_tum, evaluate  # noqa: E402
from analyze_error_bias import body_errors  # noqa: E402

DATA = Path('/results/lio_runs')
OUT = DATA / 'lio_metrics.json'
T_IB = np.array([0.0, 0.0, 0.2])  # base origin expressed in imu_link (z down)
# DLIO and the z-up FAST-LIO variant are configured with body = base_link,
# so their poses already are base poses.
ZERO_LEVER = ('dlio', 'zup')


def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def load_pose(path):
    a = np.loadtxt(path, comments='#')
    if a.ndim == 1:
        a = a[None, :]
    t, xyz, q = a[:, 0], a[:, 1:4], a[:, 4:8]
    _, idx = np.unique(t, return_index=True)
    return t[idx], xyz[idx], q[idx]


def main():
    ref_t, ref_xyz = load_tum(REF_PATH)
    rows = {}
    for d in sorted(DATA.glob('*')):
        f = d / 'odom.tum'
        if not f.is_file() or f.stat().st_size < 200:
            continue
        t, xyz, q = load_pose(f)
        if len(t) < 100:
            continue
        lever = np.zeros(3) if any(k in d.name for k in ZERO_LEVER) else T_IB
        base = np.array([p + quat_R(qi) @ lever for p, qi in zip(xyz, q)])
        r = evaluate(t, base, ref_t, ref_xyz)
        b = body_errors(r['t'], r['aligned'], r['ref'])
        m = b['moving']
        rows[d.name] = {
            'poses': int(len(t)),
            'rmseh': r['rmseh'], 'rmse3': r['rmse3'],
            'medianh': r['medianh'], 'p95h': r['p95h'], 'maxh': r['maxh'],
            'loop': r['loop'], 'path': r['path'],
            'longitudinal_mean': float(b['longitudinal'][m].mean()),
            'lateral_mean': float(b['lateral'][m].mean()),
            'vertical_mean': float(b['vertical'][m].mean()),
        }
        print(f"{d.name:18s} n={len(t):5d} h={r['rmseh']:.3f} 3D={r['rmse3']:.3f} "
              f"med={r['medianh']:.3f} p95={r['p95h']:.3f} "
              f"loop={r['loop']:.3f} path={r['path']:.1f} "
              f"lon={rows[d.name]['longitudinal_mean']:+.3f} "
              f"lat={rows[d.name]['lateral_mean']:+.3f}")

    OUT.write_text(json.dumps(rows, indent=2) + '\n')
    print('wrote', OUT)


if __name__ == '__main__':
    main()
