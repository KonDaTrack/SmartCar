#!/usr/bin/env python3
"""Plane-based camera-LiDAR calibration from a checkerboard bag.

For each view:
  * camera plane from solvePnP on the 9x6 inner corners (D=0),
  * LiDAR board plane from background differencing + Euclidean clustering,
  * plane normals/offsets give an initial R,t,
then refine point-to-plane residuals with scipy least_squares.
"""
import sys
from collections import deque

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import Image, PointCloud2

K = np.array([[384.22857666015625, 0, 318.0385437011719],
              [0, 384.22857666015625, 241.75827026367188],
              [0, 0, 1.0]])
PATTERN = (9, 6)
SQUARE = 0.10
BAG_START = 1794905798.914
TARGETS = [24.6, 37.4, 50.4, 61.0, 70.7, 81.3, 89.3, 99.3, 110.9,
           122.1, 133.1, 142.9, 155.3, 164.7, 176.9, 185.1, 199.0,
           212.4, 218.6]
BG_REL = 4.0


def st(m):
    s = m.header.stamp
    return s.sec + s.nanosec * 1e-9


def xyz_of(msg):
    names = [f.name for f in msg.fields]
    formats = [{1:'i1',2:'u1',3:'i2',4:'u2',5:'i4',6:'u4',7:'f4',8:'f8'}[f.datatype]
               for f in msg.fields]
    dt = np.dtype({'names':names, 'formats':formats,
                   'offsets':[f.offset for f in msg.fields], 'itemsize':msg.point_step})
    p = np.frombuffer(msg.data, dtype=dt)
    return np.column_stack([p['x'], p['y'], p['z']]).astype(float)


def voxel_keys(points, size=0.05):
    return set(map(tuple, np.floor(points / size).astype(np.int64)))


def clusters(points, radius=0.18):
    tree = cKDTree(points)
    seen = np.zeros(len(points), bool)
    out = []
    for i in range(len(points)):
        if seen[i]:
            continue
        q = deque([i]); seen[i] = True; idx = []
        while q:
            j = q.popleft(); idx.append(j)
            for k in tree.query_ball_point(points[j], radius):
                if not seen[k]:
                    seen[k] = True; q.append(k)
        out.append(points[idx])
    return out


def plane_fit(points, thresh=0.025, iters=1000, seed=1):
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        i = rng.choice(len(points), 3, replace=False)
        p = points[i]
        n = np.cross(p[1]-p[0], p[2]-p[0])
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        d = -float(n @ p[0])
        inl = np.abs(points @ n + d) < thresh
        if best is None or inl.sum() > best[0]:
            best = (int(inl.sum()), n, d, inl)
    if best is None or best[0] < 20:
        return None
    n, d, inl = best[1], best[2], best[3]
    q = points[inl]
    c = q.mean(0)
    _, _, vt = np.linalg.svd(q - c)
    n = vt[-1] / np.linalg.norm(vt[-1])
    d = -float(n @ c)
    inl = np.abs(points @ n + d) < thresh
    return int(inl.sum()), n, d, inl


def board_cluster(points, bg_keys):
    keep = np.array([tuple(k) not in bg_keys
                     for k in np.floor(points / 0.05).astype(np.int64)])
    new = points[keep]
    if len(new) < 100:
        return None
    cands = clusters(new)
    best = None
    for c in cands:
        if len(c) < 200:
            continue
        ctr = c.mean(0)
        q = c - ctr
        ev = np.linalg.eigvalsh(q.T @ q) / len(c)
        if ev[0] <= 0:
            continue
        planarity = ev[0] / ev[1]
        bbox = c.max(0) - c.min(0)
        if np.max(bbox) > 2.5 or np.min(bbox) < 0.2:
            continue
        score = len(c) * (1.0 - planarity)
        if best is None or score > best[0]:
            best = (score, c, planarity, bbox)
    if best is None:
        return None
    return best[1], best[2], best[3]


def main():
    bag = sys.argv[1]
    targets = np.array([BAG_START + r for r in TARGETS])
    bg_t = BAG_START + BG_REL
    nearest = [None] * len(targets)  # (dt, image msg)
    nearest_cloud = [None] * len(targets)
    bg_cloud = None
    bg_dt = 1e9
    r = SequentialReader()
    r.open(StorageOptions(uri=bag, storage_id='mcap'), ConverterOptions('', ''))
    n = 0
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/camera/camera/infra1/image_rect_raw':
            m = deserialize_message(data, Image)
            t = st(m)
            for i, tt in enumerate(targets):
                dt = abs(t - tt)
                if dt < 1.5 and (nearest[i] is None or dt < nearest[i][0]):
                    nearest[i] = (dt, m)
        elif topic == '/lslidar_point_cloud':
            m = deserialize_message(data, PointCloud2)
            t = st(m)
            p = xyz_of(m)
            dt = abs(t - bg_t)
            if dt < bg_dt:
                bg_dt, bg_cloud = dt, p
            for i, tt in enumerate(targets):
                dt = abs(t - tt)
                if dt < 1.0 and (nearest_cloud[i] is None or dt < nearest_cloud[i][0]):
                    nearest_cloud[i] = (dt, p)
        n += 1
    print('messages', n, 'background', bg_dt, 'views with data',
          sum(x is not None for x in nearest))
    bg_keys = voxel_keys(bg_cloud, 0.05)

    samples = []
    for i, (img, cl) in enumerate(zip(nearest, nearest_cloud)):
        if img is None or cl is None:
            print(f'view {i}: missing data')
            continue
        m = img[1]
        gray = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width)
        found, corners = cv2.findChessboardCorners(
            gray, PATTERN, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            print(f'view {i}: no board')
            continue
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
        obj = np.zeros((PATTERN[0]*PATTERN[1], 3), np.float32)
        obj[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2) * SQUARE
        ok, rvec, tvec = cv2.solvePnP(obj, corners, K, None,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            print(f'view {i}: solvePnP failed')
            continue
        R_cb, _ = cv2.Rodrigues(rvec)
        n_c = R_cb[:, 2]
        d_c = -float(n_c @ tvec.ravel())
        bc = board_cluster(cl[1], bg_keys)
        if bc is None:
            print(f'view {i}: no board cluster')
            continue
        pts, planarity, bbox = bc
        fit = plane_fit(pts)
        if fit is None:
            print(f'view {i}: plane fit failed')
            continue
        nin, n_l, d_l, inl = fit
        # Align normal sign with the nominal TF so all views use one branch.
        nominal = np.array([[0,0,1],[-1,0,0],[0,-1,0]], float)
        if (nominal @ n_l) @ n_c < 0:
            n_l, d_l = -n_l, -d_l
        # Keep only plane inliers as LiDAR observations.
        p_plane = pts[inl]
        samples.append(dict(n_c=n_c, d_c=d_c, n_l=n_l, d_l=d_l,
                            pts=p_plane, t=st(m), bbox=bbox,
                            R_cb=R_cb, tvec=tvec.ravel().copy(),
                            corners=corners.reshape(-1, 2).copy()))
        print(f'view {i}: t={st(m):.1f} n={len(pts)} inl={nin} '
              f'planarity={planarity:.3f} bbox={np.round(bbox,2)} '
              f'n_c={np.round(n_c,2)} n_l={np.round(n_l,2)} d_c={d_c:.3f} d_l={d_l:.3f}')

    if len(samples) < 3:
        print('not enough planes'); return
    # Initial rotation from normals (Wahba).
    H = np.zeros((3, 3))
    for s in samples:
        H += np.outer(s['n_l'], s['n_c'])
    U, _, Vt = np.linalg.svd(H)
    R0 = Vt.T @ U.T
    if np.linalg.det(R0) < 0:
        Vt[-1] *= -1
        R0 = Vt.T @ U.T
    # Initial translation from n_c . t = d_l - d_c.
    A = np.vstack([s['n_c'] for s in samples])
    b = np.array([s['d_l'] - s['d_c'] for s in samples])
    t0, *_ = np.linalg.lstsq(A, b, rcond=None)
    print('\ninitial R=\n', np.round(R0, 4), '\nt0=', np.round(t0, 4),
          '\nnormal matrix sv=', np.round(np.linalg.svd(A, compute_uv=False), 3))

    # Refine with robust point-to-plane residuals.
    def unpack(x):
        rv = x[:3]; t = x[3:]
        R, _ = cv2.Rodrigues(rv.reshape(3, 1))
        return R, t

    def residuals(x):
        R, t = unpack(x)
        out = []
        for s in samples:
            out.extend((s['pts'] @ R.T + t) @ s['n_c'] + s['d_c'])
        return np.asarray(out)

    rv0, _ = cv2.Rodrigues(R0)
    x0 = np.r_[rv0.ravel(), t0]
    sol = least_squares(residuals, x0, loss='soft_l1', f_scale=0.03,
                        max_nfev=2000, verbose=1)
    # Iteratively reject views whose board cluster is not the checkerboard.
    for _ in range(3):
        R, t = unpack(sol.x)
        res = residuals(sol.x)
        k = 0
        keep = []
        rms_list = []
        for s in samples:
            npts = len(s['pts'])
            rr = res[k:k+npts]; k += npts
            rms = float(np.sqrt(np.mean(rr**2)))
            s['rms'] = rms
            rms_list.append(rms)
            if rms < 0.08:
                keep.append(s)
        print('iteration keep %d/%d, rms=%s' %
              (len(keep), len(samples), np.round(rms_list, 3)))
        if len(keep) == len(samples) or len(keep) < 6:
            break
        samples = keep
        sol = least_squares(residuals, sol.x, loss='soft_l1', f_scale=0.03,
                            max_nfev=2000)
    R, t = unpack(sol.x)
    res = residuals(sol.x)
    print('\noptimized R=\n', np.round(R, 6), '\nt=', np.round(t, 6))
    print('residual abs: median %.4f p90 %.4f max %.4f' %
          (np.median(np.abs(res)), np.percentile(np.abs(res), 90), np.max(np.abs(res))))
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    print('per-view plane rms and board-centre reprojection error:')
    k = 0
    center_board = np.array([(PATTERN[0] - 1) * SQUARE / 2,
                             (PATTERN[1] - 1) * SQUARE / 2, 0.0])
    pix_errors = []
    for s in samples:
        npts = len(s['pts'])
        rr = res[k:k+npts]; k += npts
        cam_center = s['R_cb'] @ center_board + s['tvec']
        lidar_center = s['pts'].mean(axis=0)
        lidar_center_c = R @ lidar_center + t
        uv, _ = cv2.projectPoints(lidar_center_c.reshape(1, 1, 3), np.zeros(3),
                                  np.zeros(3), K, None)
        img_center = s['corners'].mean(axis=0)
        pe = float(np.linalg.norm(uv.reshape(2) - img_center))
        pix_errors.append(pe)
        print(f'  t={s["t"]:.1f} n={npts} rms={np.sqrt(np.mean(rr**2)):.4f} '
              f'pix_center_err={pe:.1f}px')
    print('centre reprojection: median %.1f px, max %.1f px' %
          (np.median(pix_errors), np.max(pix_errors)))
    print('board points inside image board polygon:')
    for s in samples:
        pts = s['pts'] @ R.T + t
        uv, _ = cv2.projectPoints(pts.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, None)
        uv = uv.reshape(-1, 2)
        poly = s['corners'].astype(np.float32)
        inside = np.array([cv2.pointPolygonTest(poly, tuple(q), True) > -10 for q in uv])
        print(f'  t={s["t"]:.1f} inside={inside.mean()*100:.1f}% n={len(pts)}')
    np.savetxt('/out/T_lidar_cam.txt', T, fmt='%.9f')
    print('\nT_lidar_cam (camera <- lidar):\n', T)
    print('\nT_cam_lidar (lidar <- camera):\n', np.linalg.inv(T))
    # Save a per-view summary for inspection.
    np.savetxt('/out/plane_samples.txt',
               [[s['t'], *s['n_c'], s['d_c'], *s['n_l'], s['d_l'], len(s['pts'])] for s in samples],
               fmt='%.9f')


if __name__ == '__main__':
    main()
