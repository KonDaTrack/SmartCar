import sys
import numpy as np

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import METHODS, REF_PATH, load_tum, evaluate  # noqa: E402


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

a = np.loadtxt(METHODS['kiss_tuned']['path'], comments='#')
t, xyz, q = a[:, 0], a[:, 1:4], a[:, 4:8]
_, idx = np.unique(t, return_index=True)
t, xyz, q = t[idx], xyz[idx], q[idx]
base = np.array([p + quat_R(qi) @ t_lb for p, qi in zip(xyz, q)])
ref_t, ref_xyz = load_tum(REF_PATH)
r = evaluate(t, base, ref_t, ref_xyz)
err = r['errh']; n = len(err)
print('kiss h=%.3f 3D=%.3f path=%.1f loop=%.3f'
      % (r['rmseh'], r['rmse3'], r['path'], r['loop']))
for k in range(4):
    seg = err[k * n // 4:(k + 1) * n // 4]
    print('seg%d median %.3f mean %.3f max %.3f' % (k, np.median(seg), seg.mean(), seg.max()))
d = r['aligned'] - r['ref']
dh = np.gradient(r['ref'][:, :2], axis=0)
hn = np.linalg.norm(dh, axis=1)
fwd = np.where(hn[:, None] > 1e-6, dh / np.maximum(hn, 1e-9)[:, None], 0)
right = np.column_stack([fwd[:, 1], -fwd[:, 0]])
lon = (d[:, :2] * fwd).sum(axis=1); lat = (d[:, :2] * right).sum(axis=1)
for k in range(4):
    sl = slice(k * n // 4, (k + 1) * n // 4)
    print('seg%d lon %.3f lat %.3f' % (k, np.median(lon[sl]), np.median(lat[sl])))
