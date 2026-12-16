#!/usr/bin/env python3
"""Render KISS-SLAM and GLIM point-cloud maps without a Vulkan/GL context."""
from pathlib import Path
import numpy as np
import open3d as o3d
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
from matplotlib.cm import ScalarMappable

DATA = Path('/results/newdata')
OUT = Path('/results/figures')
OUT.mkdir(parents=True, exist_ok=True)
plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 9,
    'axes.titlesize': 10, 'axes.labelsize': 9,
    'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.linewidth': 0.8, 'grid.alpha': 0.22, 'savefig.dpi': 300,
})

MAPS = {
    'kiss': {
        'label': 'KISS-SLAM tuned',
        'pcd': DATA / 'maps/kiss_tuned_map.pcd',
        'traj': DATA / 'kiss_loose/slam_output_loose/2026-11-23_09-52-56/calib_lidar_ins_rgb_20261118_v01_prepared_poses_tum.txt',
    },
    'glim': {
        'label': 'GLIM static TF',
        'pcd': DATA / 'maps/glim_static_map.pcd',
        'traj': DATA / 'glim_static/dump/traj_lidar.txt',
    },
}


def load_points(path, max_points=350_000):
    pc = o3d.io.read_point_cloud(str(path))
    pts = np.asarray(pc.points)
    if len(pts) > max_points:
        idx = np.linspace(0, len(pts) - 1, max_points).astype(np.int64)
        pts = pts[idx]
    return pts


def load_traj(path):
    a = np.loadtxt(path, comments='#')
    return a[:, 1:4]


def project(pts, yaw_deg=35.0, tilt_deg=22.0):
    """Simple orthographic perspective projection, no mplot3d dependency."""
    yaw = np.deg2rad(yaw_deg)
    tilt = np.deg2rad(tilt_deg)
    x = pts[:, 0]; y = pts[:, 1]; z = pts[:, 2]
    x1 = np.cos(yaw) * x - np.sin(yaw) * y
    y1 = np.sin(yaw) * x + np.cos(yaw) * y
    sx = x1
    sy = np.cos(tilt) * y1 - np.sin(tilt) * z
    depth = np.sin(tilt) * y1 + np.cos(tilt) * z
    return sx, sy, depth


def style_axes(ax):
    ax.grid(True, lw=0.4)
    ax.set_aspect('equal', adjustable='box')


def main():
    clouds = {}
    for key, cfg in MAPS.items():
        pts = load_points(cfg['pcd'])
        clouds[key] = pts
        print(key, 'plot points', len(pts), 'extent', np.round(pts.min(0), 2),
              np.round(pts.max(0), 2))

    zlo = min(np.percentile(clouds[k][:, 2], 1) for k in clouds)
    zhi = max(np.percentile(clouds[k][:, 2], 99) for k in clouds)
    norm = Normalize(vmin=zlo, vmax=zhi)
    cmap = 'viridis'

    fig, axes = plt.subplots(2, 2, figsize=(11.0, 9.2))
    top_axes = [axes[0, 0], axes[0, 1]]
    per_axes = [axes[1, 0], axes[1, 1]]
    for ax, key, letter in zip(top_axes, MAPS, 'ab'):
        pts = clouds[key]
        ax.scatter(pts[:, 0], pts[:, 1], c=pts[:, 2], cmap=cmap, norm=norm,
                   s=0.12, linewidths=0, rasterized=True, alpha=0.85)
        tr = load_traj(MAPS[key]['traj'])
        ax.plot(tr[:, 0], tr[:, 1], color='#D55E00', lw=1.0, alpha=0.9,
                label='Trajectory')
        ax.set_xlabel('X [m]'); ax.set_ylabel('Y [m]')
        ax.set_title(f"({letter}) {MAPS[key]['label']} — top view")
        style_axes(ax)
    top_axes[0].legend(loc='upper right', frameon=False, fontsize=7)

    for ax, key, letter in zip(per_axes, MAPS, 'cd'):
        pts = clouds[key]
        sx, sy, depth = project(pts)
        order = np.argsort(depth)
        sc = ax.scatter(sx[order], sy[order], c=pts[order, 2], cmap=cmap,
                        norm=norm, s=0.12, linewidths=0, rasterized=True,
                        alpha=0.85)
        tr = load_traj(MAPS[key]['traj'])
        tsx, tsy, td = project(tr)
        ax.plot(tsx, tsy, color='#D55E00', lw=1.0, alpha=0.9,
                label='Trajectory')
        ax.set_xlabel('Projected X [m]')
        ax.set_ylabel('Projected Y [m]')
        ax.set_title(f"({letter}) {MAPS[key]['label']} — 3-D-ish view")
        style_axes(ax)

    sm = ScalarMappable(norm=norm, cmap=cmap); sm.set_array([])
    cbar = fig.colorbar(sm, ax=axes, shrink=0.72, pad=0.02)
    cbar.set_label('Height Z [m]')
    fig.suptitle('Point-cloud maps: KISS-SLAM tuned vs GLIM static TF',
                 y=0.985)
    fig.tight_layout(rect=[0, 0, 0.94, 0.96])
    fig.savefig(OUT / 'slam_pointcloud_maps.png', bbox_inches='tight')
    plt.close(fig)

    # Individual figures, top and perspective.
    for key, cfg in MAPS.items():
        pts = clouds[key]
        for mode in ('top', '3d'):
            fig, ax = plt.subplots(figsize=(7.2, 5.9))
            if mode == 'top':
                ax.scatter(pts[:, 0], pts[:, 1], c=pts[:, 2], cmap=cmap,
                           norm=norm, s=0.16, linewidths=0, rasterized=True,
                           alpha=0.9)
                tr = load_traj(cfg['traj'])
                ax.plot(tr[:, 0], tr[:, 1], color='#D55E00', lw=1.1,
                        label='Trajectory')
                ax.set_xlabel('X [m]'); ax.set_ylabel('Y [m]')
                suffix = 'top view'
            else:
                sx, sy, depth = project(pts)
                order = np.argsort(depth)
                ax.scatter(sx[order], sy[order], c=pts[order, 2], cmap=cmap,
                           norm=norm, s=0.16, linewidths=0, rasterized=True,
                           alpha=0.9)
                tr = load_traj(cfg['traj'])
                tsx, tsy, _ = project(tr)
                ax.plot(tsx, tsy, color='#D55E00', lw=1.1, label='Trajectory')
                ax.set_xlabel('Projected X [m]')
                ax.set_ylabel('Projected Y [m]')
                suffix = '3-D-ish view'
            style_axes(ax)
            ax.set_title(f"{cfg['label']} — {suffix}")
            ax.legend(loc='upper right', frameon=False, fontsize=7)
            sm = ScalarMappable(norm=norm, cmap=cmap); sm.set_array([])
            cbar = fig.colorbar(sm, ax=ax, fraction=0.046, pad=0.03)
            cbar.set_label('Height Z [m]')
            fig.tight_layout()
            fig.savefig(OUT / f"{key}_map_{mode}.png", bbox_inches='tight')
            plt.close(fig)

    print('wrote', OUT / 'slam_pointcloud_maps.png')


if __name__ == '__main__':
    main()
