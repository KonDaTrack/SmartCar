#!/usr/bin/env python3
"""Camera-LiDAR extrinsic for the COLOR optical frame.

The 2026-11-17 checkerboard calibration gives T_cam_lidar for the D435i
infra1 optical frame. The bag's visual stream is the colour stream, which
sits 15 mm away on the D435i (from /tf_static). Compose the two.
"""
import numpy as np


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


# /tf_static from calib_lidar_ins_rgb_20261118_v01
R_opt = quat_R([-0.5, 0.5, -0.5, 0.5])          # frame -> optical
T_link_infra1opt = T(R_opt, [0, 0, 0])
T_link_colorframe = T(quat_R([0.0016, -0.0018, -0.0009, 1.0]),
                      [0.0001, 0.0150, 0.0002])
T_colorframe_coloropt = T(R_opt, [0, 0, 0])
T_link_coloropt = T_link_colorframe @ T_colorframe_coloropt

T_coloropt_infra1opt = np.linalg.inv(T_link_coloropt) @ T_link_infra1opt
print('T_color_infra1 translation (m):', np.round(T_coloropt_infra1opt[:3, 3], 6))
print('T_color_infra1 rotation (deg):',
      np.degrees(np.arccos(np.clip((np.trace(T_coloropt_infra1opt[:3, :3]) - 1) / 2,
                                   -1, 1))))

# Calibration: T_cam_lidar with cam = infra1 optical.
T_infra1_lidar = T(np.array([
    [0.999393990, -0.030818437, -0.016182613],
    [-0.018148675, -0.064622335, -0.997744747],
    [0.029703175, 0.997433796, -0.065142487]]),
    [0.049744817, -0.193433384, -0.446228323])

T_color_lidar = T_coloropt_infra1opt @ T_infra1_lidar
print('\nT_color_lidar (Rcl / Pcl for FAST-LIVO2):')
print('R =')
for row in T_color_lidar[:3, :3]:
    print('  [% .9f, % .9f, % .9f]' % tuple(row))
print('t =', np.round(T_color_lidar[:3, 3], 9).tolist())

# T_imu_lidar (L -> I) for extrinsic_T / extrinsic_R
T_imu_lidar = T(np.array([
    [0.029703175, 0.997433796, -0.065142487],
    [0.999393990, -0.030818437, -0.016182613],
    [-0.018148675, -0.064622335, -0.997744747]]),
    [1.153771677, 0.049744817, -1.263433384])
T_imu_color = T_imu_lidar @ np.linalg.inv(T_color_lidar)
print('\nT_imu_color (IMU <- colour optical):')
print('t =', np.round(T_imu_color[:3, 3], 6).tolist())
