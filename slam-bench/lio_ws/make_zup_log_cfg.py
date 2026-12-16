from pathlib import Path

s = Path('/lio_ws/configs/fastlio_zup_static.yaml').read_text()
assert 'runtime_pos_log_enable: false' in s
s = s.replace('runtime_pos_log_enable: false', 'runtime_pos_log_enable: true')
dst = Path('/lio_ws/configs/fastlio_zup_static_log.yaml')
dst.write_text(s)
print('wrote', dst)
