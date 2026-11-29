#!/usr/bin/env python3
"""Check whether the along-track bias is a LiDAR/base/RTK frame issue."""
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import METHODS, REF_PATH, load_tum, evaluate  # noqa: E402
from analyze_error_bias import body_errors, stats  # noqa: E402

DATA = Path('/results/newdata')
INS_PATH = DATA / 'ins_lidar_tum.txt'


def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def load_pose_tum(path):
    a = np.loadtxt(path, comments='#')
    t = a[:, 0]
    xyz = a[:, 1:4]
    q = a[:, 4:8]
    _, idx = np.unique(t, return_index=True)
    return t[idx], xyz[idx], q[idx]


def transform_traj(t, xyz, q, t_lidar_base):
    out = np.array([p + quat_R(qi) @ t_lidar_base for p, qi in zip(xyz, q)])
    return t, out


def body_stats(t, aligned, ref):
    b = body_errors(t, aligned, ref)
    m = b['moving']
    return {k: stats(b[k][m]) for k in ('longitudinal', 'lateral', 'vertical')}


# T_base_imu: static base_link -> imu_link: z=0.2, roll=pi.
R_bi = np.diag([1.0, -1.0, -1.0])
t_bi = np.array([0.0, 0.0, 0.2])
# T_imu_lidar from the 2026-11-17 chain calibration.
R_il = np.array([
    [0.029703175, 0.997433796, -0.065142487],
    [0.999393990, -0.030818437, -0.016182613],
    [-0.018148675, -0.064622335, -0.997744747],
])
t_il = np.array([1.153771677, 0.049744817, -1.263433384])
R_bl = R_bi @ R_il
t_bl = t_bi + R_bi @ t_il
T_lidar_base = np.linalg.inv(np.block([[R_bl, t_bl[:, None]], [0, 0, 0, 1]]))
t_lb = T_lidar_base[:3, 3]
print('T_base_lidar translation (base <- lidar):', t_bl)
print('T_lidar_base translation (lidar <- base):', t_lb)

ref_t, ref_xyz = load_tum(REF_PATH)
ins_t, ins_xyz = load_tum(INS_PATH)

for key in ('kiss_tuned', 'kiss_default', 'glim_chain', 'glim_static'):
    cfg = METHODS[key]
    t, xyz, q = load_pose_tum(cfg['path'])
    tb, xyz_base = transform_traj(t, xyz, q, t_lb)
    print('\n', key)
    for name, est_t, est_xyz, truth_t, truth_xyz in (
        ('lidar -> RTK ant1', t, xyz, ref_t, ref_xyz),
        ('base  -> RTK ant1', tb, xyz_base, ref_t, ref_xyz),
        ('lidar -> INS base', t, xyz, ins_t, ins_xyz),
        ('base  -> INS base', tb, xyz_base, ins_t, ins_xyz),
    ):
        r = evaluate(est_t, est_xyz, truth_t, truth_xyz)
        s = body_stats(r['t'], r['aligned'], r['ref'])
        print(f"  {name:18s} hRMSE={r['rmseh']:.3f} 3DRMSE={r['rmse3']:.3f} "
              f"lon={s['longitudinal']['mean']:+.3f} lat={s['lateral']['mean']:+.3f} "
              f"vert={s['vertical']['mean']:+.3f}")
