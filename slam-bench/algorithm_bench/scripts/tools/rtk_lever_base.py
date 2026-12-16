#!/usr/bin/env python3
"""Move raw RTK ant1 positions to base with a horizontal lever arm."""
import sys, bisect
from pathlib import Path
import numpy as np

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import METHODS, REF_PATH, load_tum, evaluate  # noqa: E402

DATA = Path('/results/newdata')
INS_PATH = DATA / 'ins_lidar_tum.txt'
GNSS_BAG = Path('/bags-bench/calib_lidar_ins_rgb_20261118_v01')


def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def load_pose_tum(path):
    a = np.loadtxt(path, comments='#')
    t = a[:, 0]; xyz = a[:, 1:4]; q = a[:, 4:8]
    _, idx = np.unique(t, return_index=True)
    return t[idx], xyz[idx], q[idx]


def body_means(t, aligned, ref):
    # local import to avoid circular output side effects
    from analyze_error_bias import body_errors, stats
    b = body_errors(t, aligned, ref); m = b['moving']
    return {k: stats(b[k][m]) for k in ('longitudinal', 'lateral', 'vertical')}


def main():
    # Use the existing INS TUM only for heading; GNSS positions need raw bag.
    # Read GNSS from the prepared bag is unnecessary: RTK ant1 ENU is already
    # in rtk_lidar_tum.txt, and INS heading is in ins_lidar_tum.txt.
    # ins_lidar_tum has no quaternion, so use the INS message heading via a
    # dedicated extraction would be overkill; use KISS pose heading instead.
    # Here we use a simple constant-heading approximation only to test sign.
    ref_t, ref_xyz = load_tum(REF_PATH)
    ins_t, ins_xyz = load_tum(INS_PATH)
    # INS TUM was written without heading. Use ant1 displacement course as
    # heading for the lever direction; this is accurate when moving.
    de = np.gradient(ref_xyz[:, 0], ref_t)
    dn = np.gradient(ref_xyz[:, 1], ref_t)
    heading = np.arctan2(de, dn)
    k = 11
    heading = np.convolve(np.unwrap(heading), np.ones(k) / k, mode='same')
    # Body offsets: +x forward along course, +y right.
    # ENU forward = (sin h, cos h), right = (cos h, -sin h).
    for sign in (1.0, -1.0):
        off_x = sign * (np.sin(heading) * 1.35 + np.cos(heading) * 0.03)
        off_y = sign * (np.cos(heading) * 1.35 - np.sin(heading) * 0.03)
        base_xy = ref_xyz[:, :2] - np.column_stack([off_x, off_y])
        base = np.column_stack([base_xy, ref_xyz[:, 2]])
        # evaluate KISS base trajectory
        t, xyz, q = load_pose_tum(METHODS['kiss_tuned']['path'])
        # T_lidar_base from the previous frame analysis.
        R_bi = np.diag([1.0, -1.0, -1.0]); t_bi = np.array([0.0, 0.0, 0.2])
        R_il = np.array([[0.029703175, 0.997433796, -0.065142487],
                         [0.999393990, -0.030818437, -0.016182613],
                         [-0.018148675, -0.064622335, -0.997744747]])
        t_il = np.array([1.153771677, 0.049744817, -1.263433384])
        R_bl = R_bi @ R_il; t_bl = t_bi + R_bi @ t_il
        T = np.linalg.inv(np.block([[R_bl, t_bl[:, None]], [0, 0, 0, 1]]))
        tlb = T[:3, 3]
        base_est = np.array([p + quat_R(qi) @ tlb for p, qi in zip(xyz, q)])
        r = evaluate(t, base_est, ref_t, base)
        s = body_means(r['t'], r['aligned'], r['ref'])
        print(f"lever sign {sign:+.0f}: hRMSE={r['rmseh']:.3f} 3D={r['rmse3']:.3f} "
              f"lon={s['longitudinal']['mean']:+.3f} lat={s['lateral']['mean']:+.3f} "
              f"vert={s['vertical']['mean']:+.3f}")


if __name__ == '__main__':
    main()
