#!/usr/bin/env python3
"""FAST-LIO2 vs FAST-LIVO2 comparison figures (static and calibrated extrinsic).

Same style as plot_lio_report.py. Run inside smartcar-slam-bench:
  python3 /ws/tools/slam_bench/plot_livo_vs_lio.py
Outputs /results/figures_livo (host: /home/k/SmartCar/slam-bench/figures_livo).
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.colors import Normalize

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import load_tum, evaluate  # noqa: E402

DATA = Path('/results/newdata')
LIO_RUNS = Path('/results/lio_runs')
LIVO_RUNS = Path('/results/livo_runs')
OUT = Path('/results/figures_livo')
OUT.mkdir(parents=True, exist_ok=True)
REF = DATA / 'rtk_lidar_tum.txt'

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 9,
    'axes.titlesize': 10, 'axes.labelsize': 9,
    'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.linewidth': 0.8, 'grid.alpha': 0.25, 'savefig.dpi': 300,
})

COL = {'FAST-LIO2': '#0072B2', 'FAST-LIVO2': '#D55E00'}
# imu_link -> base_link lever (FAST-LIVO2 body is imu_link, NED).
LEVER_IMU = np.array([0.0, 0.0, 0.2])


def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def load_pose(path):
    a = np.loadtxt(path, comments='#')
    t, xyz, q = a[:, 0], a[:, 1:4], a[:, 4:8]
    _, idx = np.unique(t, return_index=True)
    return t[idx], xyz[idx], q[idx]


def eval_run(path, lever):
    t, xyz, q = load_pose(path)
    base = np.array([p + quat_R(qi) @ lever for p, qi in zip(xyz, q)])
    return t, base


REF_T, REF_XYZ = load_tum(REF)

METHODS = {
    'FAST-LIO2': {
        'static': (LIO_RUNS / 'fastlio_zup_static/odom.tum', np.zeros(3)),
        'calib': (LIO_RUNS / 'fastlio_zup_calib/odom.tum', np.zeros(3))},
    'FAST-LIVO2': {
        'static': (LIVO_RUNS / 'fastlivo2_static_livo/odom.tum', LEVER_IMU),
        'calib': (LIVO_RUNS / 'fastlivo2_calib_livo/odom.tum', LEVER_IMU)},
}

RESULTS = {}


def prepare():
    for name, variants in METHODS.items():
        RESULTS[name] = {}
        for var, (path, lever) in variants.items():
            t, base = eval_run(path, lever)
            RESULTS[name][var] = evaluate(t, base, REF_T, REF_XYZ)


def colored_path(ax, xy, err, norm, lw=2.2):
    segs = np.stack([xy[:-1], xy[1:]], axis=1)
    vals = 0.5 * (err[:-1] + err[1:])
    lc = LineCollection(segs, cmap='viridis', norm=norm, linewidth=lw, zorder=3)
    lc.set_array(vals)
    ax.add_collection(lc)
    ax.autoscale()


def traj_figure():
    fig, axes = plt.subplots(2, 2, figsize=(9.6, 8.6), constrained_layout=True)
    norm = Normalize(vmin=0.0, vmax=0.6)
    for row, var in enumerate(['static', 'calib']):
        for col, name in enumerate(['FAST-LIO2', 'FAST-LIVO2']):
            ax = axes[row][col]
            r = RESULTS[name][var]
            ax.plot(r['ref'][:, 0], r['ref'][:, 1], color='0.55', lw=1.1,
                    ls='--', label='RTK', zorder=1)
            colored_path(ax, r['aligned'][:, :2], r['errh'], norm)
            ax.scatter(r['aligned'][0, 0], r['aligned'][0, 1], s=40,
                       c='#2ca02c', edgecolor='white', linewidth=0.8,
                       zorder=5, label='Start')
            ax.set_title('%s (%s)   hRMSE = %.3f m'
                         % (name, var, r['rmseh']))
            ax.set_xlabel('East [m]')
            ax.set_ylabel('North [m]')
            ax.set_aspect('equal', adjustable='datalim')
            ax.grid(True, alpha=0.25)
    sm = plt.cm.ScalarMappable(cmap='viridis', norm=norm)
    cb = fig.colorbar(sm, ax=axes, shrink=0.75, pad=0.02)
    cb.set_label('Horizontal error [m]')
    fig.savefig(OUT / 'fig1_traj.png', bbox_inches='tight')
    plt.close(fig)


def error_time_figure():
    fig, axes = plt.subplots(2, 1, figsize=(9.6, 6.2), sharex=True,
                             constrained_layout=True)
    for ax, var, letter in zip(axes, ['static', 'calib'], 'ab'):
        for name in ['FAST-LIO2', 'FAST-LIVO2']:
            r = RESULTS[name][var]
            ax.plot(r['t'] - r['t'][0], r['errh'], color=COL[name], lw=1.0,
                    alpha=0.9, label=name)
        ax.set_ylabel('Horizontal error [m]')
        ax.set_title('(%s) %s extrinsic' % (letter, var))
        ax.grid(True, alpha=0.25)
        ax.set_ylim(0, 1.0)
    axes[1].set_xlabel('Time [s]')
    axes[0].legend(loc='upper left', framealpha=0.9)
    fig.savefig(OUT / 'fig2_errors_vs_time.png', bbox_inches='tight')
    plt.close(fig)


def bar_figure():
    names = ['FAST-LIO2', 'FAST-LIVO2']
    x = np.arange(len(names))
    w = 0.36
    fig, axes = plt.subplots(1, 2, figsize=(8.6, 3.8), constrained_layout=True)
    for ax, key, title in zip(axes, ['rmseh', 'rmse3'],
                              ['(a) Horizontal RMSE', '(b) 3D RMSE']):
        s = [RESULTS[n]['static'][key] for n in names]
        c = [RESULTS[n]['calib'][key] for n in names]
        b1 = ax.bar(x - w / 2, s, w, color='#9ecae1', edgecolor='#3182bd',
                    label='Static')
        b2 = ax.bar(x + w / 2, c, w, color='#fdae6b', edgecolor='#e6550d',
                    label='Calibrated')
        for bars in (b1, b2):
            for b in bars:
                ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.01,
                        '%.3f' % b.get_height(), ha='center', va='bottom',
                        fontsize=7)
        ax.set_xticks(x)
        ax.set_xticklabels(names)
        ax.set_ylabel('RMSE [m]')
        ax.set_title(title)
        ax.grid(True, axis='y', alpha=0.25)
        ax.legend(loc='upper left')
    fig.savefig(OUT / 'fig3_rmse_bars.png', bbox_inches='tight')
    plt.close(fig)


if __name__ == '__main__':
    prepare()
    for name in RESULTS:
        for var in RESULTS[name]:
            r = RESULTS[name][var]
            print('%-11s %-6s h=%.3f 3D=%.3f med=%.3f p95=%.3f loop=%.3f '
                  'path=%.1f' % (name, var, r['rmseh'], r['rmse3'],
                                 r['medianh'], r['p95h'], r['loop'],
                                 r['path']))
    traj_figure()
    error_time_figure()
    bar_figure()
    print('figures ->', OUT)
