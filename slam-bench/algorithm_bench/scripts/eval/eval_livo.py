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


name = sys.argv[1]
lever = np.array([0.0, 0.0, 0.2])   # base origin in imu_link
a = np.loadtxt('/results/livo_runs/%s/odom.tum' % name, comments='#')
t, xyz, q = a[:, 0], a[:, 1:4], a[:, 4:8]
_, idx = np.unique(t, return_index=True)
t, xyz, q = t[idx], xyz[idx], q[idx]
base = np.array([p + quat_R(qi) @ lever for p, qi in zip(xyz, q)])
ref_t, ref_xyz = load_tum(REF_PATH)
r = evaluate(t, base, ref_t, ref_xyz)
print('%s n=%d span=%.1fs h=%.3f 3D=%.3f med=%.3f p95=%.3f loop=%.3f path=%.1f'
      % (name, len(t), t[-1] - t[0], r['rmseh'], r['rmse3'], r['medianh'],
         r['p95h'], r['loop'], r['path']))
