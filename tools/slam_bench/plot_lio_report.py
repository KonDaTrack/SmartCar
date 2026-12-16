#!/usr/bin/env python3
"""Paper-style figures for the 2026-12-01 LIO benchmark report.

Run inside smartcar-slam-bench:
  python3 /ws/tools/slam_bench/plot_lio_report.py
Outputs /results/figures_lio (host: /home/k/SmartCar/slam-bench/figures_lio).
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
RUNS = Path('/results/lio_runs')
OUT = Path('/results/figures_lio')
OUT.mkdir(parents=True, exist_ok=True)
REF = DATA / 'rtk_lidar_tum.txt'
KISS = DATA / ('kiss_loose/slam_output_loose/2026-11-23_09-52-56/'
               'calib_lidar_ins_rgb_20261118_v01_prepared_poses_tum.txt')

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 9,
    'axes.titlesize': 10, 'axes.labelsize': 9,
    'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.linewidth': 0.8, 'grid.alpha': 0.25, 'savefig.dpi': 300,
})

COL = {
    'FAST-LIO2': '#0072B2', 'Point-LIO': '#D55E00',
    'iG-LIO': '#009E73', 'DLIO': '#CC79A7',
    'KISS-SLAM': '#E69F00', 'GLIM': '#56B4E9',
}

R_bi = np.diag([1.0, -1.0, -1.0])
t_bi = np.array([0.0, 0.0, 0.2])
R_il = np.array([[0.029703175, 0.997433796, -0.065142487],
                 [0.999393990, -0.030818437, -0.016182613],
                 [-0.018148675, -0.064622335, -0.997744747]])
t_il = np.array([1.153771677, 0.049744817, -1.263433384])
T_bl = np.eye(4)
T_bl[:3, :3] = R_bi @ R_il
T_bl[:3, 3] = t_bi + R_bi @ t_il
T_LB = np.linalg.inv(T_bl)
T_LB_STATIC = np.linalg.inv(np.block([[np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]]),
                                       np.array([1.2, 0., 1.47])[:, None]], [0, 0, 0, 1]]))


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


def eval_run(kind, path, lever):
    t, xyz, q = load_pose(path)
    base = np.array([p + quat_R(qi) @ lever for p, qi in zip(xyz, q)])
    return t, base, q


REF_T, REF_XYZ = load_tum(REF)

METHODS = {
    'FAST-LIO2': {'static': ('lio', RUNS / 'fastlio_zup_static/odom.tum'),
                  'calib': ('lio', RUNS / 'fastlio_zup_calib/odom.tum')},
    'Point-LIO': {'static': ('lio', RUNS / 'pointlio_zup_static/odom.tum'),
                  'calib': ('lio', RUNS / 'pointlio_zup_calib/odom.tum')},
    'iG-LIO': {'static': ('lio', RUNS / 'iglio_zup_static/odom.tum'),
               'calib': ('lio', RUNS / 'iglio_zup_calib/odom.tum')},
    'DLIO': {'static': ('lio', RUNS / 'dlio_static/odom.tum'),
             'calib': ('lio', RUNS / 'dlio_calib/odom.tum')},
    'KISS-SLAM': {'static': ('tum', KISS),
                  'calib': ('tum', KISS)},
    'GLIM': {'static': ('tum', DATA / 'glim_static_ym90/dump/traj_lidar.txt'),
             'calib': ('tum', DATA / 'glim_static_rot_official/dump/traj_lidar.txt')},
}

RESULTS = {}


def prepare():
    for name, variants in METHODS.items():
        RESULTS[name] = {}
        for var, (kind, path) in variants.items():
            if kind == 'lio':
                t, base, q = eval_run(kind, path, np.zeros(3))
            else:
                t, base, q = eval_run(kind, path, T_LB[:3, 3])
            r = evaluate(t, base, REF_T, REF_XYZ)
            RESULTS[name][var] = r


def colored_path(ax, xy, err, norm, lw=2.2):
    segs = np.stack([xy[:-1], xy[1:]], axis=1)
    vals = 0.5 * (err[:-1] + err[1:])
    lc = LineCollection(segs, cmap='viridis', norm=norm, linewidth=lw, zorder=3)
    lc.set_array(vals)
    ax.add_collection(lc)
    ax.autoscale()


def traj_figure(var, fname):
    fig, axes = plt.subplots(2, 2, figsize=(9.2, 8.6), constrained_layout=True)
    vmax = 0.6
    norm = Normalize(vmin=0.0, vmax=vmax)
    for ax, name in zip(axes.flat, ['FAST-LIO2', 'Point-LIO', 'iG-LIO', 'DLIO']):
        r = RESULTS[name][var]
        ax.plot(r['ref'][:, 0], r['ref'][:, 1], color='0.55', lw=1.1,
                ls='--', label='RTK', zorder=1)
        colored_path(ax, r['aligned'][:, :2], r['errh'], norm)
        ax.scatter(r['aligned'][0, 0], r['aligned'][0, 1], s=40, c='#2ca02c',
                   edgecolor='white', linewidth=0.8, zorder=5, label='Start')
        ax.set_title('%s   hRMSE = %.3f m' % (name, r['rmseh']))
        ax.set_xlabel('East [m]')
        ax.set_ylabel('North [m]')
        ax.set_aspect('equal', adjustable='datalim')
        ax.grid(True, alpha=0.25)
    sm = plt.cm.ScalarMappable(cmap='viridis', norm=norm)
    cb = fig.colorbar(sm, ax=axes, shrink=0.75, pad=0.02)
    cb.set_label('Horizontal error [m]')
    fig.savefig(OUT / fname, bbox_inches='tight')
    plt.close(fig)


def error_time_figure():
    fig, axes = plt.subplots(2, 1, figsize=(9.2, 6.4), sharex=True,
                             constrained_layout=True)
    for ax, var, letter in zip(axes, ['static', 'calib'], 'ab'):
        for name in ['FAST-LIO2', 'Point-LIO', 'iG-LIO', 'DLIO']:
            r = RESULTS[name][var]
            t = r['t'] - r['t'][0]
            ax.plot(t, r['errh'], color=COL[name], lw=1.0, alpha=0.85,
                    label=name)
        r = RESULTS['KISS-SLAM'][var]
        ax.plot(r['t'] - r['t'][0], r['errh'], color=COL['KISS-SLAM'],
                lw=0.9, alpha=0.6, label='KISS-SLAM')
        r = RESULTS['GLIM'][var]
        ax.plot(r['t'] - r['t'][0], r['errh'], color=COL['GLIM'],
                lw=0.9, alpha=0.6, label='GLIM')
        ax.set_ylabel('Horizontal error [m]')
        ax.set_title('(%s) %s extrinsic' % (letter, var))
        ax.grid(True, alpha=0.25)
        ax.set_ylim(0, 2.0)
    axes[1].set_xlabel('Time [s]')
    axes[0].legend(ncol=3, loc='upper left', framealpha=0.9)
    fig.savefig(OUT / 'fig3_errors_vs_time.png', bbox_inches='tight')
    plt.close(fig)


def bar_figure():
    names = ['FAST-LIO2', 'Point-LIO', 'iG-LIO', 'DLIO', 'KISS-SLAM', 'GLIM']
    x = np.arange(len(names))
    w = 0.36
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.0), constrained_layout=True)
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
                        '%.2f' % b.get_height(), ha='center', va='bottom',
                        fontsize=6.5, rotation=90)
        ax.set_xticks(x)
        ax.set_xticklabels(names, rotation=20, ha='right')
        ax.set_ylabel('RMSE [m]')
        ax.set_title(title)
        ax.grid(True, axis='y', alpha=0.25)
        ax.legend(loc='upper left')
    fig.savefig(OUT / 'fig4_rmse_bars.png', bbox_inches='tight')
    plt.close(fig)


def pitfall_figure():
    lever_imu = np.array([0.0, 0.0, 0.2])
    cases = [
        ('Inverse translation (0, -1.2, -1.27)', RUNS / 'fastlio_static/odom.tum',
         '#CC79A7', '-', lever_imu),
        ('Correct T_imu_lidar (1.2, 0, -1.27)', RUNS / 'fastlio_static_fix/odom.tum',
         '#0072B2', '-', lever_imu),
        ('Correct, IMU rotated to base', RUNS / 'fastlio_zup_static/odom.tum',
         '#009E73', '--', np.zeros(3)),
    ]
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.3),
                             gridspec_kw={'width_ratios': [1.05, 1]},
                             constrained_layout=True)
    ax = axes[0]
    ax.plot(REF_XYZ[:, 0], REF_XYZ[:, 1], color='0.55', lw=1.2, ls='--',
            label='RTK')
    res = []
    for label, path, color, ls, lever in cases:
        t, base, q = eval_run('lio', path, lever)
        r = evaluate(t, base, REF_T, REF_XYZ)
        res.append((label, r))
        ax.plot(r['aligned'][:, 0], r['aligned'][:, 1], color=color, lw=1.5,
                ls=ls, label='%s (%.2f m)' % (label, r['rmseh']))
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('East [m]')
    ax.set_ylabel('North [m]')
    ax.set_title('(a) FAST-LIO2, static extrinsic')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='best', fontsize=7)
    ax = axes[1]
    for (label, r), (_, _, color, ls, _) in zip(res, cases):
        ax.plot(r['t'] - r['t'][0], r['errh'], color=color, lw=1.0, ls=ls,
                label=label)
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Horizontal error [m]')
    ax.set_title('(b) Horizontal error')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='upper left', fontsize=7)
    fig.savefig(OUT / 'fig5_extrinsic_pitfall.png', bbox_inches='tight')
    plt.close(fig)


if __name__ == '__main__':
    prepare()
    for name in RESULTS:
        print(name, {v: round(RESULTS[name][v]['rmseh'], 3) for v in RESULTS[name]})
    traj_figure('static', 'fig1_traj_static.png')
    traj_figure('calib', 'fig2_traj_calib.png')
    error_time_figure()
    bar_figure()
    pitfall_figure()
    print('figures ->', OUT)
