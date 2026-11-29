#!/usr/bin/env python3
"""Evaluate SLAM outputs after transforming each pose to base_link/rear axle."""
import json
from pathlib import Path
import numpy as np
import sys

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import METHODS, REF_PATH, load_tum, evaluate  # noqa: E402
from analyze_error_bias import body_errors, stats  # noqa: E402

DATA = Path('/results/newdata')
OUT = DATA / 'base_frame_metrics.json'


def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def load_pose(path):
    a = np.loadtxt(path, comments='#')
    t, xyz, q = a[:, 0], a[:, 1:4], a[:, 4:8]
    _, idx = np.unique(t, return_index=True)
    return t[idx], xyz[idx], q[idx]


# base_link -> imu_link: z=0.2, roll=pi.
R_bi = np.diag([1.0, -1.0, -1.0])
t_bi = np.array([0.0, 0.0, 0.2])
# T_imu_lidar from 2026-11-17 chain calibration.
R_il = np.array([
    [0.029703175, 0.997433796, -0.065142487],
    [0.999393990, -0.030818437, -0.016182613],
    [-0.018148675, -0.064622335, -0.997744747],
])
t_il = np.array([1.153771677, 0.049744817, -1.263433384])
# T_imu_cam from 2026-11-17 result.
R_ic = np.array([
    [0.0, 0.0, 1.0],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
])
t_ic = np.array([1.6, 0.0, -1.07])

def T(R, t):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = t
    return M

T_base_lidar = T(R_bi, t_bi) @ T(R_il, t_il)
T_lidar_base = np.linalg.inv(T_base_lidar)
t_lb = T_lidar_base[:3, 3]
T_base_cam = T(R_bi, t_bi) @ T(R_ic, t_ic)
T_cam_base = np.linalg.inv(T_base_cam)
t_cb = T_cam_base[:3, 3]

print('T_lidar_base translation:', np.round(t_lb, 4))
print('T_cam_base translation:  ', np.round(t_cb, 4))

ref_t, ref_xyz = load_tum(REF_PATH)
rows = {}


def add(name, path, t_cb, truth_t, truth_xyz):
    t, xyz, q = load_pose(path)
    base = np.array([p + quat_R(qi) @ t_cb for p, qi in zip(xyz, q)])
    r = evaluate(t, base, truth_t, truth_xyz)
    b = body_errors(r['t'], r['aligned'], r['ref'])
    m = b['moving']
    rows[name] = {
        'rmseh': r['rmseh'], 'rmse3': r['rmse3'],
        'medianh': r['medianh'], 'p95h': r['p95h'], 'maxh': r['maxh'],
        'loop': r['loop'], 'path': r['path'],
        'longitudinal_mean': float(b['longitudinal'][m].mean()),
        'lateral_mean': float(b['lateral'][m].mean()),
        'vertical_mean': float(b['vertical'][m].mean()),
    }
    print(f"{name:18s} h={r['rmseh']:.3f} 3D={r['rmse3']:.3f} "
          f"med={r['medianh']:.3f} p95={r['p95h']:.3f} max={r['maxh']:.3f} "
          f"loop={r['loop']:.3f} lon={rows[name]['longitudinal_mean']:+.3f} "
          f"lat={rows[name]['lateral_mean']:+.3f}")


# KISS/GLIM: output is LiDAR frame; truth is the LiDAR bag RTK.
for key in ('kiss_tuned', 'kiss_default', 'glim_chain', 'glim_static'):
    add(key, METHODS[key]['path'], t_lb, ref_t, ref_xyz)
# ORB: output is camera frame; truth is the camera bag RTK.
cam_ref_t, cam_ref_xyz = load_tum(DATA / 'rtk_tum.txt')
add('orb2_stereo', DATA / 'orb2_stereo_clean/CameraTrajectory.tum', t_cb, cam_ref_t, cam_ref_xyz)
add('orb3_stereo', DATA / 'orb3_stereo_clean/CameraTrajectory.tum', t_cb, cam_ref_t, cam_ref_xyz)
add('orb2_mono', DATA / 'orb2_out/KeyFrameTrajectory.txt', t_cb, cam_ref_t, cam_ref_xyz)
add('orb3_mono', DATA / 'orb3_mono_clean/KeyFrameTrajectory.txt', t_cb, cam_ref_t, cam_ref_xyz)

OUT.write_text(json.dumps(rows, indent=2) + '\n')
print('wrote', OUT)
