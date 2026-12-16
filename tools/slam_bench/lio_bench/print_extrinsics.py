import math
import numpy as np


def T(R, t):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = t
    return M


def Rz(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def quat(R):
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s; x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s; z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s; z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s; z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s; z = 0.25 * s
    return np.array([x, y, z, w])


def show(name, M):
    R, t = M[:3, :3], M[:3, 3]
    print('==', name)
    print('R =')
    for row in R:
        print('  [% .9f, % .9f, % .9f]' % tuple(row))
    print('t = [%.9f, %.9f, %.9f]' % tuple(t))
    print('q(xyzw) = [%.9f, %.9f, %.9f, %.9f]' % tuple(quat(R)))
    print('TUM = [%.9f, %.9f, %.9f, %.9f, %.9f, %.9f, %.9f]'
          % (t[0], t[1], t[2], *quat(R)))


T_BI = T(np.diag([1.0, -1.0, -1.0]), [0.0, 0.0, 0.2])
T_BI_inv = np.linalg.inv(T_BI)
T_BL_static = T(Rz(-90), [1.2, 0.0, 1.47])
R_il = np.array([[0.029703175, 0.997433796, -0.065142487],
                 [0.999393990, -0.030818437, -0.016182613],
                 [-0.018148675, -0.064622335, -0.997744747]])
t_il = np.array([1.153771677, 0.049744817, -1.263433384])
T_IL_calib = T(R_il, t_il)
T_BL_calib = T_BI @ T_IL_calib

for label, T_BL in [('static', T_BL_static), ('calib', T_BL_calib)]:
    show('T_base_imu (%s, same)' % label, T_BI)
    show('T_base_lidar (%s)' % label, T_BL)
    show('T_lidar_base (%s)' % label, np.linalg.inv(T_BL))
    show('T_imu_lidar (%s)' % label, T_BI_inv @ T_BL)
    show('T_lidar_imu (%s)' % label, np.linalg.inv(T_BI_inv @ T_BL))
