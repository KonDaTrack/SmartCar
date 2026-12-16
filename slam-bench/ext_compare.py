import math
import numpy as np


def Rz(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def Ry(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rx(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def ang(A, B):
    c = (np.trace(A.T @ B) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def parse(line):
    v = [float(x) for x in line.split()]
    eul = v[7:10]
    t = np.array(v[10:13])
    R = Rz(eul[2]) @ Ry(eul[1]) @ Rx(eul[0])
    return R, t, eul


lines = open('/results/lio_runs/fastlio_static_est/mat_pre.txt').read().splitlines()
R0, t0, e0 = parse(lines[0])
R1, t1, e1 = parse(lines[-1])

R_static = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1.0]])
t_static = np.array([0.0, -1.2, -1.27])
R_calib = quat_R([0.71733297, 0.695920817, -0.029028068, 0.016881882])
t_calib = np.array([-0.106914995, -1.230923822, -1.184619464])

print('init euler deg', np.round(e0, 3), 't', np.round(t0, 4))
print('final euler deg', np.round(e1, 3), 't', np.round(t1, 4))
print('estimated vs static: rot %.2f deg, |dt| %.3f m' % (ang(R1, R_static), np.linalg.norm(t1 - t_static)))
print('estimated vs calib : rot %.2f deg, |dt| %.3f m' % (ang(R1, R_calib), np.linalg.norm(t1 - t_calib)))
