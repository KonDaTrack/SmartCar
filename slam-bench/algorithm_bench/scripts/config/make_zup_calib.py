import re
from pathlib import Path

# T_base_lidar (calibrated) = T_BI * T_IL
R_BL = ('0.029703176, 0.997433796, -0.065142487, '
        '-0.999393990, 0.030818437, 0.016182612, '
        '0.018148674, 0.064622335, 0.997744747')
T_BL = '1.153771678, -0.049744817, 1.463433384'

s = Path('/lio_ws/configs/fastlio_calib.yaml').read_text()
s, n = re.subn(r'imu_topic:\s*"[^"]*"', 'imu_topic:  "/imu/zup"', s, count=1)
assert n == 1
s, n = re.subn(r'extrinsic_T:\s*\[[^\]]*\]', 'extrinsic_T: [ %s ]' % T_BL,
               s, count=1, flags=re.S)
assert n == 1
s, n = re.subn(r'extrinsic_R:\s*\[[^\]]*\]', 'extrinsic_R: [ %s ]' % R_BL,
               s, count=1, flags=re.S)
assert n == 1
dst = Path('/lio_ws/configs/fastlio_zup_calib.yaml')
dst.write_text(s)
print('wrote', dst)
