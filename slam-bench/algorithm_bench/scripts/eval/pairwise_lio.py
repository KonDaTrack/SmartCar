import itertools
import numpy as np


def load(name):
    a = np.loadtxt('/results/lio_runs/%s/odom.tum' % name, comments='#')
    t, p = a[:, 0], a[:, 1:4]
    _, idx = np.unique(t, return_index=True)
    return t[idx], p[idx]


def umeyama(src, dst):
    mu_s = src.mean(0); mu_d = dst.mean(0)
    xs = src - mu_s; xd = dst - mu_d
    U, S, Vt = np.linalg.svd((xd.T @ xs) / len(src))
    D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ D @ Vt
    return R, mu_d - R @ mu_s


names = ['fastlio_static', 'pointlio_static', 'iglio_static', 'dlio_static']
data = {n: load(n) for n in names}
for a, b in itertools.combinations(names, 2):
    ta, pa = data[a]; tb, pb = data[b]
    lo = max(ta[0], tb[0]); hi = min(ta[-1], tb[-1])
    t = np.linspace(lo, hi, 1200)
    A = np.column_stack([np.interp(t, ta, pa[:, i]) for i in range(3)])
    B = np.column_stack([np.interp(t, tb, pb[:, i]) for i in range(3)])
    R, tr = umeyama(B, A)
    diff = (R @ B.T).T + tr - A
    print('%s vs %s: rmse %.3f med %.3f p95 %.3f'
          % (a, b, np.sqrt((diff ** 2).sum(1).mean()),
             np.median(np.linalg.norm(diff, axis=1)),
             np.percentile(np.linalg.norm(diff, axis=1), 95)))
