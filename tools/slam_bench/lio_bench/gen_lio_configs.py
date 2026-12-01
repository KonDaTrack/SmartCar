#!/usr/bin/env python3
"""Generate FAST-LIO / Point-LIO / DLIO / iG-LIO configs for two extrinsics.

Convention: the algorithms' body frame is imu_link (NED, z down).
T_imu_lidar = T_LI maps LiDAR points into the IMU frame:
    p_imu = R_LI * p_lidar + t_LI

Variant "static": static TF with the correct -90 deg yaw, no gravity fix.
Variant "calib":  chain calibration result (2026-11-17), no gravity fix.
"""
import math
import re
from pathlib import Path

WS = Path('/lio_ws')
SRC = WS / 'src'
OUT = WS / 'configs'

LID_TOPIC = '/lslidar_point_cloud'
IMU_TOPIC = '/imu/data'


def quat_R(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def flat9(R):
    return [R[i][j] for i in range(3) for j in range(3)]


def fmt(v):
    return ', '.join('%.9f' % x for x in v)


VARIANTS = {
    'static': {
        'R': [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
        't': [0.0, -1.2, -1.27],
    },
    'calib': {
        'R': quat_R([0.71733297, 0.695920817, -0.029028068, 0.016881882]),
        't': [-0.106914995, -1.230923822, -1.184619464],
    },
}

# Use a clean, gravity-aligned world in Point-LIO (no preset tilt).
GRAVITY = [0.0, 0.0, -9.80665]


def sub_one(pattern, repl, text):
    text, n = re.subn(pattern, repl, text, count=1, flags=re.S)
    assert n == 1, pattern
    return text


def make_fastlio(var, cfg):
    t = SRC / 'fast_lio/config/velodyne.yaml'
    s = t.read_text()
    s = sub_one(r'lid_topic:\s*"[^"]*"', 'lid_topic:  "%s"' % LID_TOPIC, s)
    s = sub_one(r'imu_topic:\s*"[^"]*"', 'imu_topic:  "%s"' % IMU_TOPIC, s)
    s = sub_one(r'scan_line:\s*\d+', 'scan_line: 16', s)
    s = sub_one(r'timestamp_unit:\s*\d+', 'timestamp_unit: 0', s)
    s = sub_one(r'blind:\s*[\d.]+', 'blind: 0.5', s)
    s = sub_one(r'extrinsic_T:\s*\[[^\]]*\]',
                'extrinsic_T: [ %s ]' % fmt(cfg['t']), s)
    s = sub_one(r'extrinsic_R:\s*\[[^\]]*\]',
                'extrinsic_R: [ %s ]' % fmt(flat9(cfg['R'])), s)
    s = sub_one(r'scan_publish_en:\s*true', 'scan_publish_en:  false', s)
    s = sub_one(r'dense_publish_en:\s*true', 'dense_publish_en: false', s)
    s = sub_one(r'pcd_save_en:\s*true', 'pcd_save_en: false', s)
    s = s.replace('        feature_extract_enable: false',
                  '        use_sim_time: true\n        feature_extract_enable: false', 1)
    return s


def make_pointlio(var, cfg):
    t = SRC / 'point_lio/config/velody16.yaml'
    s = t.read_text()
    s = sub_one(r'lid_topic:\s*"[^"]*"', 'lid_topic: "%s"' % LID_TOPIC, s)
    s = sub_one(r'imu_topic:\s*"[^"]*"', 'imu_topic: "%s"' % IMU_TOPIC, s)
    s = sub_one(r'scan_line:\s*\d+', 'scan_line: 16', s)
    s = sub_one(r'timestamp_unit:\s*\d+', 'timestamp_unit: 0', s)
    s = sub_one(r'blind:\s*[\d.]+', 'blind: 0.5', s)
    s = sub_one(r'gravity:\s*\[[^\]]*\]',
                'gravity: [ %s ]' % fmt(GRAVITY), s)
    s = sub_one(r'gravity_init:\s*\[[^\]]*\]',
                'gravity_init: [ %s ]' % fmt(GRAVITY), s)
    s = sub_one(r'extrinsic_T:\s*\[[^\]]*\]',
                'extrinsic_T: [ %s ]' % fmt(cfg['t']), s)
    s = sub_one(r'extrinsic_R:\s*\[[^\]]*\]',
                'extrinsic_R: [ %s ]' % fmt(flat9(cfg['R'])), s)
    s = sub_one(r'path_en:\s*True', 'path_en: False', s)
    s = sub_one(r'scan_publish_en:\s*True', 'scan_publish_en: False', s)
    s = sub_one(r'tf_send_en:\s*True', 'tf_send_en: False', s)
    s = s.replace('        use_imu_as_input: False',
                  '        use_sim_time: True\n        use_imu_as_input: False', 1)
    return s


def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def matvec(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def transpose(A):
    return [[A[j][i] for j in range(3)] for i in range(3)]


# base_link -> imu_link: z=0.2, roll=pi (imu_link is NED).
R_BI = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
T_BI = [0.0, 0.0, 0.2]


def make_dlio(var, cfg):
    """DLIO baselink is the real base_link (z up).

    baselink2imu   = T_base_imu  (Rx(180), t=(0,0,0.2))
    baselink2lidar = T_base_lidar = T_base_imu * T_imu_lidar
    """
    t = SRC / 'dlio/cfg/params.yaml'
    s = t.read_text()
    s = sub_one(r'frames/baselink: \S+', 'frames/baselink: base_link', s)
    s = sub_one(r'frames/lidar: \S+', 'frames/lidar: rslidar', s)
    s = sub_one(r'frames/imu: \S+', 'frames/imu: imu_link', s)
    s = sub_one(r'odom/computeTimeOffset: \w+',
                'odom/computeTimeOffset: false', s)
    s = sub_one(r'map/waitUntilMove: \w+', 'map/waitUntilMove: false', s)
    # T_IL = inv(T_LI); T_BL = T_BI @ T_IL.
    R_il = transpose(cfg['R'])
    t_il = [-x for x in matvec(R_il, cfg['t'])]
    R_bl = matmul(R_BI, R_il)
    t_bl = [T_BI[i] + matvec(R_BI, t_il)[i] for i in range(3)]
    s += (
        '\n    # extrinsics: baselink = base_link; IMU is NED\n'
        '    extrinsics/baselink2imu/t: [ 0.0, 0.0, 0.2 ]\n'
        '    extrinsics/baselink2imu/R: [ %s ]\n'
        '    extrinsics/baselink2lidar/t: [ %s ]\n'
        '    extrinsics/baselink2lidar/R: [ %s ]\n'
        % (fmt(flat9(R_BI)), fmt(t_bl), fmt(flat9(R_bl)))
    )
    return s


def make_iglio(var, cfg):
    t = SRC / 'ig_lio/config/velodyne.yaml'
    s = t.read_text()
    s = sub_one(r'odom/lidar_topic:\s*\S+',
                'odom/lidar_topic: %s' % LID_TOPIC, s)
    s = sub_one(r'odom/imu_topic:\s*\S+',
                'odom/imu_topic: %s' % IMU_TOPIC, s)
    s = sub_one(r'odom/time_scale:\s*[\d.]+', 'odom/time_scale: 1000.0', s)
    s = sub_one(r'odom/point_filter_num:\s*\d+',
                'odom/point_filter_num: 4', s)
    s = sub_one(r'extrinsics/imu2lidar/t:\s*\[[^\]]*\]',
                'extrinsics/imu2lidar/t: [ %s ]' % fmt(cfg['t']), s)
    s = sub_one(r'extrinsics/imu2lidar/r:\s*\[[^\]]*\]',
                'extrinsics/imu2lidar/r: [ %s ]' % fmt(flat9(cfg['R'])), s)
    # No map->odom TF exists while replaying this bag; lookupTransform would
    # block 1 s per scan in publish_odom_To_map(). odom->odom is identity.
    s = sub_one(r'map/map_frame:\s*\S+', 'map/map_frame: odom', s)
    s = s.replace('  ros__parameters:', '  ros__parameters:\n    use_sim_time: true', 1)
    return s


MAKERS = {
    'fastlio': ('fastlio', make_fastlio),
    'pointlio': ('pointlio', make_pointlio),
    'dlio': ('dlio', make_dlio),
    'iglio': ('iglio', make_iglio),
}

if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    for name, (prefix, fn) in MAKERS.items():
        for var, cfg in VARIANTS.items():
            p = OUT / ('%s_%s.yaml' % (prefix, var))
            p.write_text(fn(var, cfg))
            print('wrote', p)
    for var, cfg in VARIANTS.items():
        print(var, 't=', ['%.6f' % x for x in cfg['t']])
        print(' R=', [[round(x, 6) for x in row] for row in cfg['R']])
