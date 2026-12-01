import re
from pathlib import Path

# Correct T_imu_lidar (LiDAR -> IMU) translation for the NED body:
# LiDAR origin in imu_link = (1.2, 0, -1.27).
T_FIX = '1.200000000, 0.000000000, -1.270000000'


def sub1(pat, repl, s):
    s, n = re.subn(pat, repl, s, count=1, flags=re.S)
    assert n == 1, pat
    return s


for algo in ('fastlio', 'pointlio', 'iglio'):
    src = Path('/lio_ws/configs/%s_static.yaml' % algo)
    s = src.read_text()
    if algo == 'iglio':
        s = sub1(r'extrinsics/imu2lidar/t:\s*\[[^\]]*\]',
                 'extrinsics/imu2lidar/t: [ %s ]' % T_FIX, s)
    else:
        s = sub1(r'extrinsic_T:\s*\[[^\]]*\]',
                 'extrinsic_T: [ %s ]' % T_FIX, s)
    dst = Path('/lio_ws/configs/%s_static_fix.yaml' % algo)
    dst.write_text(s)
    print('wrote', dst)
