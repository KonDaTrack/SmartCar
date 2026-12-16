#!/usr/bin/env python3
"""Analyze signed error direction/bias for the SLAM comparison.

Run in smartcar-slam-bench:
  python3 /ws/tools/slam_bench/analyze_error_bias.py

Outputs:
  /results/figures/error_bias.png
  /results/figures/error_bias.json
"""
import json
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
from matplotlib.cm import ScalarMappable

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import METHODS, REF_PATH, load_tum, umeyama, evaluate  # noqa: E402

OUT = Path('/results/figures')
OUT.mkdir(parents=True, exist_ok=True)
plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 9,
    'axes.titlesize': 10, 'axes.labelsize': 9,
    'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.linewidth': 0.8, 'grid.alpha': 0.25, 'savefig.dpi': 300,
})


def initial_frame_alignment(est_t, est_xyz, ref_t, ref_xyz, n_init=300):
    """Align only the first N overlapping samples, then apply to all."""
    mask = (est_t >= ref_t[0]) & (est_t <= ref_t[-1])
    t = est_t[mask]
    p = est_xyz[mask]
    ref = np.column_stack([np.interp(t, ref_t, ref_xyz[:, i]) for i in range(3)])
    n = min(n_init, len(t))
    R, tr = umeyama(p[:n], ref[:n])
    aligned = (R @ p.T).T + tr
    return t, aligned, ref


def body_errors(t, aligned, ref):
    """Signed error projected onto truth-course forward/left/up."""
    de = np.gradient(ref[:, 0], t)
    dn = np.gradient(ref[:, 1], t)
    speed = np.hypot(de, dn)
    heading = np.arctan2(de, dn)  # 0 north, clockwise; ENU forward
    # smooth heading over ~1 s, avoid noise
    k = 11
    if len(heading) > k:
        heading = np.convolve(np.unwrap(heading), np.ones(k) / k, mode='same')
    fwd = np.column_stack([np.sin(heading), np.cos(heading)])
    left = np.column_stack([-np.cos(heading), np.sin(heading)])
    e = aligned - ref
    lon = np.einsum('ij,ij->i', e[:, :2], fwd)
    lat = np.einsum('ij,ij->i', e[:, :2], left)
    up = e[:, 2]
    return {
        't': t, 'speed': speed, 'heading': heading,
        'longitudinal': lon, 'lateral': lat, 'vertical': up,
        'moving': speed > 0.2,
    }


def stats(a):
    a = np.asarray(a)
    return {
        'mean': float(a.mean()), 'median': float(np.median(a)),
        'std': float(a.std()), 'rms': float(np.sqrt(np.mean(a ** 2))),
        'p05': float(np.percentile(a, 5)), 'p95': float(np.percentile(a, 95)),
    }


def main():
    ref_t, ref_xyz = load_tum(REF_PATH)
    all_results = {}
    fig, axes = plt.subplots(2, 2, figsize=(11, 8.2))
    ax_ts, ax_hist, ax_bars, ax_quiver = axes.ravel()

    for key, cfg in METHODS.items():
        t, xyz = load_tum(cfg['path'])
        r_se3 = evaluate(t, xyz, ref_t, ref_xyz)
        b = body_errors(r_se3['t'], r_se3['aligned'], r_se3['ref'])
        m = b['moving']
        residual = r_se3['aligned'] - r_se3['ref']
        rec = {
            'se3': {k: r_se3[k] for k in ('rmseh', 'rmse3', 'meanh', 'medianh',
                                           'p95h', 'maxh', 'loop', 'path')},
            'enu_se3_residual_mean': residual.mean(axis=0).tolist(),
            'body_se3': {
                'longitudinal': stats(b['longitudinal'][m]),
                'lateral': stats(b['lateral'][m]),
                'vertical': stats(b['vertical'][m]),
                'n_moving': int(m.sum()),
            },
        }
        all_results[key] = rec
        print(key)
        print('  enu residual mean SE3:', np.round(rec['enu_se3_residual_mean'], 4))
        for comp in ('longitudinal', 'lateral', 'vertical'):
            s = rec['body_se3'][comp]
            print(f"  {comp:12s} mean={s['mean']:+.3f} median={s['median']:+.3f} "
                  f"rms={s['rms']:.3f} p05={s['p05']:+.3f} p95={s['p95']:+.3f}")

    # Use KISS tuned for the time-series/histogram/quiver panels.
    key = 'kiss_tuned'
    cfg = METHODS[key]
    t, xyz = load_tum(cfg['path'])
    r_kiss = evaluate(t, xyz, ref_t, ref_xyz)
    b = body_errors(r_kiss['t'], r_kiss['aligned'], r_kiss['ref'])
    m = b['moving']
    tt = r_kiss['t'] - r_kiss['t'][0]

    lon_plot = np.where(m, b['longitudinal'], np.nan)
    lat_plot = np.where(m, b['lateral'], np.nan)
    ver_plot = np.where(m, b['vertical'], np.nan)
    ax_ts.plot(tt, lon_plot, color='#0072B2', lw=1.2, label='Longitudinal')
    ax_ts.plot(tt, lat_plot, color='#D55E00', lw=1.2, label='Lateral (left +)')
    ax_ts.plot(tt, ver_plot, color='#009E73', lw=1.2, label='Vertical')
    ax_ts.axhline(0, color='0.45', lw=0.7)
    ax_ts.set_xlabel('Time [s]')
    ax_ts.set_ylabel('Signed error [m]')
    ax_ts.set_ylim(-1.5, 1.8)
    ax_ts.set_title('(a) KISS tuned: signed body-frame error (moving only)', loc='left')
    ax_ts.grid(True, lw=0.5)
    ax_ts.legend(frameon=False, ncol=3, fontsize=7)

    bins = np.linspace(-2.5, 2.5, 61)
    ax_hist.hist(b['longitudinal'][m], bins=bins, color='#0072B2',
                 alpha=0.55, label='Longitudinal')
    ax_hist.hist(b['lateral'][m], bins=bins, color='#D55E00',
                 alpha=0.55, label='Lateral')
    ax_hist.axvline(0, color='0.45', lw=0.7)
    ax_hist.axvline(b['longitudinal'][m].mean(), color='#0072B2', lw=1.2, ls='--')
    ax_hist.axvline(b['lateral'][m].mean(), color='#D55E00', lw=1.2, ls='--')
    ax_hist.set_xlabel('Signed error [m]')
    ax_hist.set_ylabel('Count')
    ax_hist.set_title('(b) KISS tuned: error distribution (moving)', loc='left')
    ax_hist.grid(True, lw=0.5)
    ax_hist.legend(frameon=False, fontsize=7)

    keys = list(METHODS)
    comps = ['longitudinal', 'lateral', 'vertical']
    colors = ['#0072B2', '#D55E00', '#009E73']
    x = np.arange(len(keys))
    w = 0.24
    for j, (comp, color) in enumerate(zip(comps, colors)):
        vals = [all_results[k]['body_se3'][comp]['mean'] for k in keys]
        ax_bars.bar(x + (j - 1) * w, vals, w, color=color, alpha=0.8,
                    edgecolor='white', linewidth=0.7, label=comp)
    ax_bars.axhline(0, color='0.45', lw=0.7)
    ax_bars.set_xticks(x)
    ax_bars.set_xticklabels([METHODS[k]['label'].replace(' (', '\n(') for k in keys],
                            fontsize=7)
    ax_bars.set_ylabel('Mean signed error [m]')
    ax_bars.set_title('(c) Mean body-frame bias (SE(3)-aligned)', loc='left')
    ax_bars.grid(True, axis='y', lw=0.5)
    ax_bars.legend(frameon=False, ncol=3, fontsize=7)

    # Body-frame scatter: along-track vs cross-track residual.
    ax_quiver.scatter(b['longitudinal'][m], b['lateral'][m], s=5, alpha=0.28,
                      c='#D55E00', edgecolors='none', label='Samples')
    ax_quiver.axhline(0, color='0.55', lw=0.7)
    ax_quiver.axvline(0, color='0.55', lw=0.7)
    ax_quiver.scatter([b['longitudinal'][m].mean()], [b['lateral'][m].mean()],
                      s=55, marker='X', c='#0072B2', edgecolors='white',
                      linewidth=0.8, zorder=5, label='Mean')
    ax_quiver.set_xlabel('Longitudinal error [m]  (forward +)')
    ax_quiver.set_ylabel('Lateral error [m]  (left +)')
    ax_quiver.set_xlim(-1.5, 1.8)
    ax_quiver.set_ylim(-1.8, 1.8)
    ax_quiver.set_aspect('equal', adjustable='box')
    ax_quiver.set_title('(d) KISS tuned: along/cross-track residual', loc='left')
    ax_quiver.grid(True, lw=0.5)
    ax_quiver.legend(frameon=False, fontsize=7)

    fig.suptitle('Signed error direction and fixed-bias check', y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(OUT / 'error_bias.png', bbox_inches='tight')
    plt.close(fig)
    (OUT / 'error_bias.json').write_text(json.dumps(all_results, indent=2) + '\n')
    print('wrote', OUT / 'error_bias.png')


if __name__ == '__main__':
    main()
