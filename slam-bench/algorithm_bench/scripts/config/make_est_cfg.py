from pathlib import Path

for var in ('static', 'calib'):
    src = Path('/lio_ws/configs/fastlio_%s.yaml' % var)
    s = src.read_text()
    s = s.replace('extrinsic_est_en:  false', 'extrinsic_est_en:  true')
    s = s.replace('runtime_pos_log_enable: false', 'runtime_pos_log_enable: true')
    assert 'extrinsic_est_en:  true' in s
    assert 'runtime_pos_log_enable: true' in s
    dst = Path('/lio_ws/configs/fastlio_%s_est.yaml' % var)
    dst.write_text(s)
    print('wrote', dst)
