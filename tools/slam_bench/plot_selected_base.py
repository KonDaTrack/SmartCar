#!/usr/bin/env python3
"""Paper-style figures for KISS tuned and GLIM static in base/rear-axle frame."""
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import Normalize
from matplotlib.cm import ScalarMappable

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import load_tum, evaluate  # noqa: E402

DATA = Path('/results/newdata')
OUT = Path('/results/figures')
OUT.mkdir(parents=True, exist_ok=True)
REF = DATA / 'rtk_lidar_tum.txt'

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 9,
    'axes.titlesize': 10, 'axes.labelsize': 9,
    'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.linewidth': 0.8, 'grid.alpha': 0.25, 'savefig.dpi': 300,
})

CASES = {
    'kiss': {
        'label': 'KISS-SLAM tuned',
        'path': DATA / 'kiss_loose/slam_output_loose/2026-11-23_09-52-56/calib_lidar_ins_rgb_20261118_v01_prepared_poses_tum.txt',
        'color': '#0072B2', 'ls': '-',
    },
    'glim': {
        'label': 'GLIM static TF',
        'path': DATA / 'glim_static/dump/traj_lidar.txt',
        'color': '#CC79A7', 'ls': '--',
    },
}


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


# base_link <- imu_link: z=0.2, roll=pi; imu <- lidar from calibration.
R_bi = np.diag([1.0, -1.0, -1.0])
t_bi = np.array([0.0, 0.0, 0.2])
R_il = np.array([
    [0.029703175, 0.997433796, -0.065142487],
    [0.999393990, -0.030818437, -0.016182613],
    [-0.018148675, -0.064622335, -0.997744747],
])
t_il = np.array([1.153771677, 0.049744817, -1.263433384])
T_base_lidar = np.eye(4)
T_base_lidar[:3, :3] = R_bi @ R_il
T_base_lidar[:3, 3] = t_bi + R_bi @ t_il
T_lidar_base = np.linalg.inv(T_base_lidar)
t_lidar_base = T_lidar_base[:3, 3]


def colored_path(ax, xy, err, norm, lw=2.3):
    segs = np.stack([xy[:-1], xy[1:]], axis=1)
    vals = 0.5 * (err[:-1] + err[1:])
    lc = LineCollection(segs, cmap='viridis', norm=norm, linewidth=lw, zorder=3)
    lc.set_array(vals)
    ax.add_collection(lc)
    ax.autoscale()


def main():
    ref_t, ref_xyz = load_tum(REF)
    res = {}
    for key, cfg in CASES.items():
        t, xyz, q = load_pose(cfg['path'])
        base = np.array([p + quat_R(qi) @ t_lidar_base for p, qi in zip(xyz, q)])
        res[key] = evaluate(t, base, ref_t, ref_xyz)
        res[key]['cfg'] = cfg
        print(key, 'hRMSE', res[key]['rmseh'], '3D', res[key]['rmse3'])

    # Error color scale: the two selected trajectories stay below 1 m.
    norm = Normalize(vmin=0.0, vmax=1.0)
    cmap = 'viridis'

    all_pts = np.vstack(
        [res[k]['ref'][:, :2] for k in res] +
        [res[k]['aligned'][:, :2] for k in res])
    xmin, ymin = all_pts.min(axis=0) - 3
    xmax, ymax = all_pts.max(axis=0) + 3

    # ---- combined paper figure ----
    fig = plt.figure(figsize=(10.4, 8.8))
    gs = fig.add_gridspec(2, 2, left=0.08, right=0.98, top=0.90,
                          bottom=0.16, wspace=0.18, hspace=0.30)
    ax_map = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])]
    ax_cdf = fig.add_subplot(gs[1, 0])
    ax_time = fig.add_subplot(gs[1, 1])

    for ax, key, letter in zip(ax_map, res, 'ab'):
        r = res[key]
        cfg = r['cfg']
        ax.plot(r['ref'][:, 0], r['ref'][:, 1], color='0.55', lw=1.1,
                ls='--', label='RTK ant1', zorder=1)
        colored_path(ax, r['aligned'][:, :2], r['errh'], norm, lw=2.3)
        ax.scatter(r['aligned'][0, 0], r['aligned'][0, 1], s=48,
                   c='#2ca02c', edgecolor='white', linewidth=0.8,
                   zorder=5, label='Start')
        ax.scatter(r['aligned'][-1, 0], r['aligned'][-1, 1], s=48,
                   marker='s', c='#d62728', edgecolor='white',
                   linewidth=0.8, zorder=5, label='End')
        ax.set_xlim(xmin, xmax); ax.set_ylim(ymin, ymax)
        ax.set_aspect('equal', adjustable='box')
        ax.grid(True, lw=0.5)
        ax.set_title(f"({letter}) {cfg['label']} — base frame\n"
                     f"horizontal RMSE {r['rmseh']:.2f} m | "
                     f"max {r['maxh']:.2f} m", loc='left')
        ax.set_xlabel('East [m]'); ax.set_ylabel('North [m]')
    ax_map[0].legend(loc='upper left', frameon=False, fontsize=7)

    for key in res:
        r = res[key]; cfg = r['cfg']
        e = np.sort(r['errh'])
        ax_cdf.plot(e, 100 * np.arange(1, len(e) + 1) / len(e),
                    color=cfg['color'], ls=cfg['ls'], lw=1.6,
                    label=cfg['label'])
        tt = r['t'] - r['t'][0]
        ax_time.plot(tt, r['errh'], color=cfg['color'], ls=cfg['ls'],
                     lw=1.2, label=cfg['label'])
    ax_cdf.axhline(90, color='0.55', lw=0.7, ls=':')
    ax_cdf.text(0.02, 91.5, '90%', color='0.45', fontsize=7,
                transform=ax_cdf.get_yaxis_transform())
    ax_cdf.set_xlim(0, 1.0); ax_cdf.set_ylim(0, 100)
    ax_cdf.set_xlabel('Horizontal position error [m]')
    ax_cdf.set_ylabel('CDF [%]')
    ax_cdf.grid(True, lw=0.5)
    ax_cdf.legend(loc='lower right', frameon=False, fontsize=7)
    ax_cdf.set_title('(c) Cumulative error distribution', loc='left')

    ax_time.set_xlabel('Time [s]')
    ax_time.set_ylabel('Horizontal position error [m]')
    ax_time.set_ylim(0, 1.0)
    ax_time.grid(True, lw=0.5)
    ax_time.legend(loc='upper left', frameon=False, fontsize=7)
    ax_time.set_title('(d) Error over time', loc='left')

    sm = ScalarMappable(norm=norm, cmap=cmap); sm.set_array([])
    cax = fig.add_axes([0.18, 0.055, 0.64, 0.018])
    cbar = fig.colorbar(sm, cax=cax, orientation='horizontal')
    cbar.set_label('Horizontal position error [m]', labelpad=2)
    fig.suptitle('Trajectory error after LiDAR→base transform '
                 '(RTK ant1 reference)', y=0.98)
    fig.savefig(OUT / 'slam_selected_base.png', bbox_inches='tight')
    plt.close(fig)

    # ---- individual large maps ----
    for key in res:
        r = res[key]; cfg = r['cfg']
        fig, ax = plt.subplots(figsize=(7.2, 5.8))
        ax.plot(r['ref'][:, 0], r['ref'][:, 1], color='0.55', lw=1.2,
                ls='--', label='RTK ant1')
        colored_path(ax, r['aligned'][:, :2], r['errh'], norm, lw=2.7)
        ax.scatter(r['aligned'][0, 0], r['aligned'][0, 1], s=55,
                   c='#2ca02c', edgecolor='white', linewidth=0.8,
                   zorder=5, label='Start')
        ax.scatter(r['aligned'][-1, 0], r['aligned'][-1, 1], s=55,
                   marker='s', c='#d62728', edgecolor='white',
                   linewidth=0.8, zorder=5, label='End')
        ax.set_aspect('equal', adjustable='box')
        ax.grid(True, lw=0.5)
        ax.set_xlabel('East [m]'); ax.set_ylabel('North [m]')
        ax.set_title(f"{cfg['label']} — base frame\n"
                     f"horizontal RMSE {r['rmseh']:.2f} m, "
                     f"max {r['maxh']:.2f} m")
        ax.legend(loc='upper left', frameon=False, fontsize=8)
        sm = ScalarMappable(norm=norm, cmap=cmap); sm.set_array([])
        cbar = fig.colorbar(sm, ax=ax, fraction=0.046, pad=0.03)
        cbar.set_label('Horizontal position error [m]')
        fig.tight_layout()
        name = 'kiss_tuned_base_map.png' if key == 'kiss' else 'glim_static_base_map.png'
        fig.savefig(OUT / name, bbox_inches='tight')
        plt.close(fig)

    print('wrote', OUT / 'slam_selected_base.png')


if __name__ == '__main__':
    main()
