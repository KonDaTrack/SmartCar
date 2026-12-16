import numpy as np


def load(p):
    a = np.loadtxt(p, comments='#')
    t, x = a[:, 0], a[:, 1:4]
    _, idx = np.unique(t, return_index=True)
    return t[idx], x[idx]


def umeyama(src, dst):
    mu_s = src.mean(0); mu_d = dst.mean(0)
    xs = src - mu_s; xd = dst - mu_d
    U, S, Vt = np.linalg.svd((xd.T @ xs) / len(src))
    D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ D @ Vt
    return R, mu_d - R @ mu_s


ta, pa = load('/results/newdata/glim_static_ym90/dump/traj_lidar.txt')
tb, pb = load('/results/newdata/glim_zup_static/dump/traj_lidar.txt')
lo = max(ta[0], tb[0]); hi = min(ta[-1], tb[-1])
t = np.linspace(lo, hi, 1500)
A = np.column_stack([np.interp(t, ta, pa[:, i]) for i in range(3)])
B = np.column_stack([np.interp(t, tb, pb[:, i]) for i in range(3)])
R, tr = umeyama(B, A)
d = (R @ B.T).T + tr - A
e = np.linalg.norm(np.diff(A, axis=0), axis=1).sum()
print('glim NED vs z-up: rmse %.4f m, med %.4f, p95 %.4f, path %.1f'
      % (np.sqrt((d ** 2).sum(1).mean()), np.median(np.linalg.norm(d, axis=1)),
         np.percentile(np.linalg.norm(d, axis=1), 95), e))
