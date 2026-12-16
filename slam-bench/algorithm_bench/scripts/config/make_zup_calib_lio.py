import re
from pathlib import Path

R_BL = ('0.029703176, 0.997433796, -0.065142487, '
        '-0.999393990, 0.030818437, 0.016182612, '
        '0.018148674, 0.064622335, 0.997744747')
T_BL = '1.153771678, -0.049744817, 1.463433384'


def sub1(pat, repl, s):
    s, n = re.subn(pat, repl, s, count=1, flags=re.S)
    assert n == 1, pat
    return s


for algo in ('pointlio', 'iglio'):
    s = Path('/lio_ws/configs/%s_zup_static.yaml' % algo).read_text()
    if algo == 'pointlio':
        s = sub1(r'extrinsic_T:\s*\[[^\]]*\]', 'extrinsic_T: [ %s ]' % T_BL, s)
        s = sub1(r'extrinsic_R:\s*\[[^\]]*\]', 'extrinsic_R: [ %s ]' % R_BL, s)
    else:
        s = sub1(r'extrinsics/imu2lidar/t:\s*\[[^\]]*\]',
                 'extrinsics/imu2lidar/t: [ %s ]' % T_BL, s)
        s = sub1(r'extrinsics/imu2lidar/r:\s*\[[^\]]*\]',
                 'extrinsics/imu2lidar/r: [ %s ]' % R_BL, s)
    dst = Path('/lio_ws/configs/%s_zup_calib.yaml' % algo)
    dst.write_text(s)
    print('wrote', dst)
