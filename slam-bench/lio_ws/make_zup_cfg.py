from pathlib import Path

src = Path('/lio_ws/configs/fastlio_static.yaml')
s = src.read_text()
s = s.replace('imu_topic:  "/imu/data"', 'imu_topic:  "/imu/zup"')
s = s.replace('extrinsic_T: [ 0.000000000, -1.200000000, -1.270000000 ]',
              'extrinsic_T: [ 1.200000000, 0.000000000, 1.470000000 ]')
s = s.replace(
    'extrinsic_R: [ 0.000000000, 1.000000000, 0.000000000, '
    '1.000000000, 0.000000000, 0.000000000, 0.000000000, 0.000000000, -1.000000000 ]',
    'extrinsic_R: [ 0.000000000, 1.000000000, 0.000000000, '
    '-1.000000000, 0.000000000, 0.000000000, 0.000000000, 0.000000000, 1.000000000 ]')
assert '/imu/zup' in s and '-1.000000000, 0.000000000, 0.000000000' in s
dst = Path('/lio_ws/configs/fastlio_zup_static.yaml')
dst.write_text(s)
print('wrote', dst)
