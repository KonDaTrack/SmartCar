import re
import shutil
from pathlib import Path

SRC = Path('/results/newdata/glim_static_ym90/config')
DST = Path('/results/newdata/glim_zup_static/config')
if DST.exists():
    shutil.rmtree(DST.parent)
DST.mkdir(parents=True)
for f in SRC.iterdir():
    shutil.copy2(f, DST / f.name)

# T_lidar_imu = T_lidar_base * T_base_imu = inv(T_base_lidar), static:
# R = Rz(+90), t = (0, -1.2, -1.47); q = (0, 0, +0.7071, 0.7071).
vals = [0.0, -1.2, -1.47,
        0.0, 0.0, 0.7071067811865476, 0.7071067811865476]
p = DST / 'config_sensors.json'
text = p.read_text()
block = '"T_lidar_imu": [\n' + ',\n'.join('      %.12f' % v for v in vals) + '\n    ]'
text, n = re.subn(r'"T_lidar_imu"\s*:\s*\[[^\]]*\]', block, text, count=1)
assert n == 1
p.write_text(text)

p = DST / 'config_ros.json'
text = p.read_text()
text, n = re.subn(r'"imu_topic":\s*"[^"]*"', '"imu_topic": "/imu/data"', text, count=1)
assert n == 1
text, n = re.subn(r'"imu_frame_id":\s*"[^"]*"', '"imu_frame_id": "base_link"', text, count=1)
assert n == 1
p.write_text(text)
print('wrote', DST)
print(block)
