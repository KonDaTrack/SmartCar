import glob
import os
import sys
import numpy as np

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import REF_PATH, load_tum, evaluate  # noqa: E402


def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def T(R, t):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = t
    return M


R_bi = np.diag([1.0, -1.0, -1.0]); t_bi = np.array([0.0, 0.0, 0.2])
R_il = np.array([[0.029703175, 0.997433796, -0.065142487],
                 [0.999393990, -0.030818437, -0.016182613],
                 [-0.018148675, -0.064622335, -0.997744747]])
t_il = np.array([1.153771677, 0.049744817, -1.263433384])
t_lb = np.linalg.inv(T(R_bi, t_bi) @ T(R_il, t_il))[:3, 3]

ref_t, ref_xyz = load_tum(REF_PATH)
for p in sorted(glob.glob('/results/newdata/glim_td_sweep/td_*/dump/traj_lidar.txt')):
    name = os.path.basename(os.path.dirname(os.path.dirname(p)))
    a = np.loadtxt(p, comments='#')
    t, xyz, q = a[:, 0], a[:, 1:4], a[:, 4:8]
    _, idx = np.unique(t, return_index=True)
    t, xyz, q = t[idx], xyz[idx], q[idx]
    base = np.array([pp + quat_R(qi) @ t_lb for pp, qi in zip(xyz, q)])
    r = evaluate(t, base, ref_t, ref_xyz)
    print('%6s h=%.3f 3D=%.3f p95=%.3f loop=%.3f path=%.1f'
          % (name, r['rmseh'], r['rmse3'], r['p95h'], r['loop'], r['path']))
