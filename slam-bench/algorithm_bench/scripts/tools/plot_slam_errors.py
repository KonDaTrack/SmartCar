#!/usr/bin/env python3
"""Paper-style error plots for the 2026-11-18 SLAM comparison.

Run inside the smartcar-slam-bench container:
  python3 /ws/tools/slam_bench/plot_slam_errors.py
Outputs go to /results/figures (host: /home/k/SmartCar/slam-bench/figures).
"""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import Normalize
from matplotlib.cm import ScalarMappable

DATA = Path('/results/newdata')
OUT = Path('/results/figures')
OUT.mkdir(parents=True, exist_ok=True)

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 9,
    'axes.titlesize': 10, 'axes.labelsize': 9,
    'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.linewidth': 0.8, 'grid.alpha': 0.25,
    'savefig.dpi': 300,
})

METHODS = {
    'kiss_tuned': {
        'label': 'KISS-SLAM (tuned)',
        'path': DATA / 'kiss_loose/slam_output_loose/2026-11-23_09-52-56/calib_lidar_ins_rgb_20261118_v01_prepared_poses_tum.txt',
        'color': '#0072B2', 'marker': 'o', 'ls': '-',
    },
    'kiss_default': {
        'label': 'KISS-SLAM (default)',
        'path': DATA / 'kiss_default/slam_output/2026-11-23_09-51-57/calib_lidar_ins_rgb_20261118_v01_prepared_poses_tum.txt',
        'color': '#E69F00', 'marker': 's', 'ls': '--',
    },
    'glim_chain': {
        'label': 'GLIM (chain extrinsic)',
        'path': DATA / 'glim/dump/traj_lidar.txt',
        'color': '#009E73', 'marker': '^', 'ls': '-.',
    },
    'glim_static': {
        'label': 'GLIM (static TF)',
        'path': DATA / 'glim_static/dump/traj_lidar.txt',
        'color': '#CC79A7', 'marker': 'D', 'ls': ':',
    },
}
REF_PATH = DATA / 'rtk_lidar_tum.txt'


def load_tum(path):
    a = np.loadtxt(path, comments='#')
    if a.ndim == 1:
        a = a[None, :]
    t = a[:, 0]
    xyz = a[:, 1:4]
    _, idx = np.unique(t, return_index=True)
    return t[idx], xyz[idx]


def umeyama(src, dst):
    mu_s = src.mean(axis=0)
    mu_d = dst.mean(axis=0)
    xs = src - mu_s
    xd = dst - mu_d
    C = (xd.T @ xs) / len(src)
    U, S, Vt = np.linalg.svd(C)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ D @ Vt
    t = mu_d - R @ mu_s
    return R, t


def evaluate(est_t, est_xyz, ref_t, ref_xyz):
    mask = (est_t >= ref_t[0]) & (est_t <= ref_t[-1])
    t = est_t[mask]
    p = est_xyz[mask]
    ref = np.column_stack([np.interp(t, ref_t, ref_xyz[:, i]) for i in range(3)])
    R, tr = umeyama(p, ref)
    aligned = (R @ p.T).T + tr
    err3 = np.linalg.norm(aligned - ref, axis=1)
    errh = np.linalg.norm(aligned[:, :2] - ref[:, :2], axis=1)
    return {
        't': t, 'aligned': aligned, 'ref': ref,
        'err3': err3, 'errh': errh,
        'rmse3': float(np.sqrt(np.mean(err3 ** 2))),
        'rmseh': float(np.sqrt(np.mean(errh ** 2))),
        'meanh': float(errh.mean()), 'medianh': float(np.median(errh)),
        'p95h': float(np.percentile(errh, 95)), 'maxh': float(errh.max()),
        'loop': float(np.linalg.norm(aligned[-1] - aligned[0])),
        'path': float(np.linalg.norm(np.diff(aligned, axis=0), axis=1).sum()),
    }


def colored_path(ax, xy, err, cmap='viridis', norm=None, lw=2.2):
    segs = np.stack([xy[:-1], xy[1:]], axis=1)
    vals = 0.5 * (err[:-1] + err[1:])
    lc = LineCollection(segs, cmap=cmap, norm=norm, linewidth=lw, zorder=3)
    lc.set_array(vals)
    ax.add_collection(lc)
    ax.autoscale()


def main():
    ref_t, ref_xyz = load_tum(REF_PATH)
    results = {}
    for key, cfg in METHODS.items():
        t, xyz = load_tum(cfg['path'])
        results[key] = evaluate(t, xyz, ref_t, ref_xyz)
        r = results[key]
        print(f"{key:14s} rmseh={r['rmseh']:.3f} rmse3={r['rmse3']:.3f} "
              f"p95h={r['p95h']:.3f} maxh={r['maxh']:.3f} "
              f"loop={r['loop']:.3f} path={r['path']:.3f}")

    vmax = 2.5
    norm = Normalize(vmin=0.0, vmax=vmax)
    cmap = 'viridis'
    fig, axes = plt.subplots(2, 2, figsize=(10.2, 8.8), sharex=True, sharey=True)
    order = ['kiss_tuned', 'kiss_default', 'glim_chain', 'glim_static']
    all_xy = [results[k]['ref'][:, :2] for k in order]
    all_xy += [results[k]['aligned'][:, :2] for k in order]
    all_xy = np.vstack(all_xy)
    xmin, ymin = all_xy.min(axis=0) - 3
    xmax, ymax = all_xy.max(axis=0) + 3
    panel_letters = 'abcd'
    for ax, key, letter in zip(axes.ravel(), order, panel_letters):
        r = results[key]
        ax.plot(r['ref'][:, 0], r['ref'][:, 1], color='0.55', lw=1.1,
                ls='--', label='RTK ant1', zorder=1)
        colored_path(ax, r['aligned'][:, :2], r['errh'], cmap=cmap, norm=norm, lw=2.2)
        ax.scatter(r['aligned'][0, 0], r['aligned'][0, 1], s=45, c='#2ca02c',
                   edgecolor='white', linewidth=0.8, zorder=5, label='Start')
        ax.scatter(r['aligned'][-1, 0], r['aligned'][-1, 1], s=45, marker='s',
                   c='#d62728', edgecolor='white', linewidth=0.8, zorder=5, label='End')
        ax.set_xlim(xmin, xmax); ax.set_ylim(ymin, ymax)
        ax.set_aspect('equal', adjustable='box')
        ax.grid(True, lw=0.5)
        ax.set_title(f"({letter}) {METHODS[key]['label']}\n"
                     f"horizontal RMSE {r['rmseh']:.2f} m | max {r['maxh']:.2f} m",
                     loc='left')
        ax.set_xlabel('East [m]')
        ax.set_ylabel('North [m]')
    axes[0, 0].legend(loc='upper left', frameon=False, fontsize=7)
    sm = ScalarMappable(norm=norm, cmap=cmap)
    sm.set_array([])
    fig.subplots_adjust(left=0.08, right=0.98, top=0.90, bottom=0.12,
                        wspace=0.18, hspace=0.30)
    cax = fig.add_axes([0.18, 0.055, 0.64, 0.018])
    cbar = fig.colorbar(sm, cax=cax, orientation='horizontal')
    cbar.set_label('Horizontal position error [m]', labelpad=2)
    fig.suptitle('Trajectory error maps against RTK ant1 (aligned in SE(3))', y=0.98)
    fig.savefig(OUT / 'slam_error_maps.png', bbox_inches='tight')
    plt.close(fig)

    fig = plt.figure(figsize=(11.0, 8.2))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1], hspace=0.38, wspace=0.28)
    ax1 = fig.add_subplot(gs[0, 0])
    ax2 = fig.add_subplot(gs[0, 1])
    ax3 = fig.add_subplot(gs[1, 0])
    ax4 = fig.add_subplot(gs[1, 1])

    for key in order:
        cfg = METHODS[key]; r = results[key]
        tt = r['t'] - r['t'][0]
        ax1.plot(tt, r['errh'], color=cfg['color'], ls=cfg['ls'], lw=1.2,
                 label=cfg['label'])
    ax1.set_xlabel('Time [s]')
    ax1.set_ylabel('Horizontal position error [m]')
    ax1.set_ylim(0, max(2.4, max(results[k]['maxh'] for k in order) * 1.05))
    ax1.grid(True, lw=0.5)
    ax1.legend(loc='upper left', frameon=False, fontsize=7)
    ax1.set_title('(a) Error over time', loc='left')

    for key in order:
        cfg = METHODS[key]; r = results[key]
        e = np.sort(r['errh'])
        ax2.plot(e, 100 * np.arange(1, len(e) + 1) / len(e),
                 color=cfg['color'], ls=cfg['ls'], lw=1.5, label=cfg['label'])
    ax2.axhline(90, color='0.55', lw=0.7, ls=':')
    ax2.text(0.02, 91.5, '90%', color='0.45', fontsize=7, transform=ax2.get_yaxis_transform())
    ax2.set_xlabel('Horizontal position error [m]')
    ax2.set_ylabel('CDF [%]')
    ax2.set_xlim(0, 2.4)
    ax2.set_ylim(0, 100)
    ax2.grid(True, lw=0.5)
    ax2.legend(loc='lower right', frameon=False, fontsize=7)
    ax2.set_title('(b) Cumulative error distribution', loc='left')

    x = np.arange(len(order))
    width = 0.24
    for j, (mname, vals, hatch) in enumerate([
        ('Horizontal RMSE', [results[k]['rmseh'] for k in order], None),
        ('3-D RMSE', [results[k]['rmse3'] for k in order], '//'),
        ('Loop error', [results[k]['loop'] for k in order], '..'),
    ]):
        ax3.bar(x + (j - 1) * width, vals, width, label=mname,
                color=[METHODS[k]['color'] for k in order],
                alpha=0.88 if j == 0 else 0.55,
                edgecolor='white', linewidth=0.7, hatch=hatch)
    ax3.set_xticks(x)
    ax3.set_xticklabels([METHODS[k]['label'].replace(' (', '\n(') for k in order],
                        fontsize=7)
    ax3.set_ylabel('Error [m]')
    ax3.grid(True, axis='y', lw=0.5)
    ax3.legend(frameon=False, fontsize=7, ncol=3, loc='upper left')
    ax3.set_title('(c) ATE and loop error', loc='left')

    ax4.axis('off')
    short = {
        'kiss_tuned': 'KISS tuned',
        'kiss_default': 'KISS default',
        'glim_chain': 'GLIM chain',
        'glim_static': 'GLIM static',
    }
    cell_text = []
    for k in order:
        r = results[k]
        cell_text.append([
            short[k],
            f"{r['path']:.1f}",
            f"{r['rmseh']:.2f}",
            f"{r['rmse3']:.2f}",
            f"{r['loop']:.2f}",
        ])
    table = ax4.table(
        cellText=cell_text,
        colLabels=['Method', 'Path [m]', 'RMSE h [m]', 'RMSE 3D [m]', 'Loop [m]'],
        loc='center', cellLoc='center', colLoc='center')
    table.auto_set_font_size(False)
    table.set_fontsize(7.2)
    table.scale(1.0, 1.55)
    for (row, col), cell in table.get_celld().items():
        cell.set_edgecolor('0.85')
        cell.set_linewidth(0.6)
        if row == 0:
            cell.set_facecolor('#f1f3f5')
    ax4.set_title('(d) Summary metrics', loc='left')
    fig.suptitle('SLAM trajectory errors against RTK ant1 (SE(3)-aligned)', y=0.985)
    fig.savefig(OUT / 'slam_error_summary.png', bbox_inches='tight')
    plt.close(fig)

    # Dedicated KISS tuned figure for a paper panel.
    key = 'kiss_tuned'
    r = results[key]
    fig, ax = plt.subplots(figsize=(7.2, 5.8))
    ax.plot(r['ref'][:, 0], r['ref'][:, 1], color='0.55', lw=1.2,
            ls='--', label='RTK ant1')
    colored_path(ax, r['aligned'][:, :2], r['errh'], cmap=cmap, norm=norm, lw=2.6)
    ax.scatter(r['aligned'][0, 0], r['aligned'][0, 1], s=55, c='#2ca02c',
               edgecolor='white', linewidth=0.8, zorder=5, label='Start')
    ax.scatter(r['aligned'][-1, 0], r['aligned'][-1, 1], s=55, marker='s',
               c='#d62728', edgecolor='white', linewidth=0.8, zorder=5, label='End')
    ax.set_aspect('equal', adjustable='box')
    ax.grid(True, lw=0.5)
    ax.set_xlabel('East [m]')
    ax.set_ylabel('North [m]')
    ax.set_title(f"KISS-SLAM (tuned): horizontal RMSE {r['rmseh']:.2f} m, "
                 f"max {r['maxh']:.2f} m")
    ax.legend(loc='upper left', frameon=False, fontsize=8)
    sm = ScalarMappable(norm=norm, cmap=cmap)
    sm.set_array([])
    cbar = fig.colorbar(sm, ax=ax, fraction=0.046, pad=0.03)
    cbar.set_label('Horizontal position error [m]')
    fig.tight_layout()
    fig.savefig(OUT / 'kiss_tuned_error_map.png', bbox_inches='tight')
    plt.close(fig)

    summary = {k: {key: results[k][key] for key in
                  ('rmseh', 'rmse3', 'meanh', 'medianh', 'p95h', 'maxh', 'loop', 'path')}
               for k in order}
    (OUT / 'slam_metrics.json').write_text(json.dumps(summary, indent=2) + '\n')
    print('wrote', OUT)


if __name__ == '__main__':
    main()
