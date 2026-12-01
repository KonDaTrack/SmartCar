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
a = np.loadtxt('/results/lio_runs/%s/odom.tum' % name, comments='#')
t, xyz, q = a[:, 0], a[:, 1:4], a[:, 4:8]
_, idx = np.unique(t, return_index=True)
t, xyz, q = t[idx], xyz[idx], q[idx]
ref_t, ref_xyz = load_tum(REF_PATH)

levers = {
    '0 (raw output)': [0, 0, 0],
    'imu->base (0,0,0.2)': [0, 0, 0.2],
    'imu->base (0,0,-0.2)': [0, 0, -0.2],
    'lidar origin in imu (1.2,0,-1.27)': [1.2, 0, -1.27],
    'lidar->base lever ~ (-1.2,0,1.47)': [-1.2, 0, 1.47],
    't_LI translation (0,-1.2,-1.27)': [0, -1.2, -1.27],
}
for label, lv in levers.items():
    lv = np.array(lv, dtype=float)
    base = np.array([p + quat_R(qi) @ lv for p, qi in zip(xyz, q)])
    r = evaluate(t, base, ref_t, ref_xyz)
    print('%-38s h=%.3f 3D=%.3f med=%.3f loop=%.3f'
          % (label, r['rmseh'], r['rmse3'], r['medianh'], r['loop']))
