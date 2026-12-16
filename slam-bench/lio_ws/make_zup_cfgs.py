import re
from pathlib import Path

R_BL = ('0.000000000, 1.000000000, 0.000000000, '
        '-1.000000000, 0.000000000, 0.000000000, '
        '0.000000000, 0.000000000, 1.000000000')
T_BL = '1.200000000, 0.000000000, 1.470000000'


def sub1(pat, repl, s):
    s, n = re.subn(pat, repl, s, count=1, flags=re.S)
    assert n == 1, pat
    return s


for algo in ('pointlio', 'iglio'):
    src = Path('/lio_ws/configs/%s_static.yaml' % algo)
    s = src.read_text()
    if algo == 'pointlio':
        s = sub1(r'imu_topic:\s*"[^"]*"', 'imu_topic: "/imu/zup"', s)
        s = sub1(r'extrinsic_T:\s*\[[^\]]*\]',
                 'extrinsic_T: [ %s ]' % T_BL, s)
        s = sub1(r'extrinsic_R:\s*\[[^\]]*\]',
                 'extrinsic_R: [ %s ]' % R_BL, s)
    else:
        s = sub1(r'odom/imu_topic:\s*\S+', 'odom/imu_topic: /imu/zup', s)
        s = sub1(r'extrinsics/imu2lidar/t:\s*\[[^\]]*\]',
                 'extrinsics/imu2lidar/t: [ %s ]' % T_BL, s)
        s = sub1(r'extrinsics/imu2lidar/r:\s*\[[^\]]*\]',
                 'extrinsics/imu2lidar/r: [ %s ]' % R_BL, s)
    dst = Path('/lio_ws/configs/%s_zup_static.yaml' % algo)
    dst.write_text(s)
    print('wrote', dst)
