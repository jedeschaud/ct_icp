#!/usr/bin/env python3
"""Independent KITTI odometry evaluation (re-implementation of the KITTI devkit's evaluate_odometry.cpp)
of the trajectory written by run_odometry (<out>/<label>.PLY, LiDAR-frame poses with timestamps).

The estimated poses are interpolated at the ground-truth timestamps (i + 0.5) * 0.1 s used by CT-ICP for
KITTI, mapped to the camera frame with the calib.txt Tr of KITTI seq 04 (P_cam = Tr P_lidar Tr^-1), and
compared with poses/04.txt: translation error averaged over all sub-sequences of 100..800 m, start every
10 frames (devkit), reported in %.
Usage: eval_kitti_rte.py <poses.PLY> <gt.txt>
"""
import sys

import numpy as np

# KITTI odometry calib.txt Tr (velodyne -> left camera) for sequences 04-10
TR = np.array([[-1.857739385241e-03, -9.999659513510e-01, -8.039975204516e-03, -4.784029760483e-03],
               [-6.481465826011e-03, 8.051860151134e-03, -9.999466081774e-01, -7.337429464231e-02],
               [9.999773098287e-01, -1.805528627661e-03, -6.496203536139e-03, -3.339968064433e-01],
               [0, 0, 0, 1]])


def read_ply_poses(path):
    data = open(path, 'rb').read()
    head, body = data.split(b'end_header\n', 1)
    props = []
    for ln in head.decode().splitlines():
        if ln.startswith('element pose'):
            n = int(ln.split()[2])
        elif ln.startswith('property'):
            props.append((ln.split()[2], {'double': 'f8', 'int': 'i4', 'float': 'f4'}[ln.split()[1]]))
    arr = np.frombuffer(body, dtype=np.dtype([(k, '<' + t) for k, t in props]), count=n)
    return arr


def quat_to_rot(q):  # x, y, z, w
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def slerp(q0, q1, a):
    d = np.dot(q0, q1)
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + a * (q1 - q0)
        return q / np.linalg.norm(q)
    th = np.arccos(d)
    return (np.sin((1 - a) * th) * q0 + np.sin(a * th) * q1) / np.sin(th)


def interp(arr, t):
    ts = arr['dest_t']
    i = int(np.clip(np.searchsorted(ts, t) - 1, 0, len(ts) - 2))
    a = float(np.clip((t - ts[i]) / (ts[i + 1] - ts[i]), 0, 1))
    q0 = np.array([arr['qx'][i], arr['qy'][i], arr['qz'][i], arr['qw'][i]])
    q1 = np.array([arr['qx'][i + 1], arr['qy'][i + 1], arr['qz'][i + 1], arr['qw'][i + 1]])
    p0 = np.array([arr['x'][i], arr['y'][i], arr['z'][i]])
    p1 = np.array([arr['x'][i + 1], arr['y'][i + 1], arr['z'][i + 1]])
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(slerp(q0, q1, a))
    T[:3, 3] = (1 - a) * p0 + a * p1
    return T


def main(ply, gt_path):
    est = read_ply_poses(ply)
    gt_all = [np.vstack([np.array(l.split(), float).reshape(3, 4), [0, 0, 0, 1]]) for l in open(gt_path) if l.strip()]
    tmax = est['dest_t'].max()
    idx = [i for i in range(len(gt_all)) if (i + 0.5) * 0.1 <= tmax + 1e-9]
    gt = [gt_all[i] for i in idx]
    Tinv = np.linalg.inv(TR)
    es = [TR @ interp(est, (i + 0.5) * 0.1) @ Tinv for i in idx]
    # align first pose (both trajectories start at identity in their frames)
    e0inv, g0inv = np.linalg.inv(es[0]), np.linalg.inv(gt[0])
    es = [e0inv @ e for e in es]
    gt = [g0inv @ g for g in gt]
    dist = np.concatenate([[0], np.cumsum([np.linalg.norm(gt[i][:3, 3] - gt[i - 1][:3, 3]) for i in range(1, len(gt))])])
    errs = []
    for first in range(0, len(gt), 10):
        for L in [100, 200, 300, 400, 500, 600, 700, 800]:
            last = np.searchsorted(dist, dist[first] + L)
            if last >= len(gt):
                continue
            dg = np.linalg.inv(gt[first]) @ gt[last]
            de = np.linalg.inv(es[first]) @ es[last]
            E = np.linalg.inv(de) @ dg
            errs.append(np.linalg.norm(E[:3, 3]) / L)
    ate = np.mean([np.linalg.norm(e[:3, 3] - g[:3, 3]) for e, g in zip(es, gt)])
    print('[eval] independent devkit-style RTE: %.3f %% over %d segments, %d poses, length %.1f m, mean ATE %.2f m'
          % (100 * np.mean(errs), len(errs), len(gt), dist[-1], ate))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
