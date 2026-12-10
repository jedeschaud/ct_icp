#!/usr/bin/env python3
"""Convert KITTI velodyne .bin scans into the PLY "frames" layout read by CT-ICP's KITTI/KITTI_raw datasets.

  <out_dir>/frame_0000.ply, frame_0001.ply, ...   (binary little endian, vertex: float x, y, z, timestamp)

Per-point timestamps are estimated linearly from the azimuth (as the paper does for KITTI-raw / KITTI-360):
the HDL-64 rotates clockwise seen from above and the KITTI scans start/end behind the car, so
alpha = (pi - atan2(y, x)) / (2 pi) in [0, 1].  Frame i covers [0.1 i, 0.1 (i + 1)] s, matching the
ground-truth timestamps (i + 0.5) * 0.1 assigned by ct_icp::LoadPoses for KITTI.
Usage: kitti_bin_to_ply.py <velodyne_dir> <out_dir>
"""
import os
import sys

import numpy as np


def main(src, dst):
    os.makedirs(dst, exist_ok=True)
    files = sorted(f for f in os.listdir(src) if f.endswith('.bin'))
    for i, name in enumerate(files):
        pts = np.fromfile(os.path.join(src, name), dtype=np.float32).reshape(-1, 4)
        alpha = (np.pi - np.arctan2(pts[:, 1], pts[:, 0])) / (2.0 * np.pi)
        out = np.empty((pts.shape[0], 4), dtype='<f4')
        out[:, :3] = pts[:, :3]
        out[:, 3] = (i + np.clip(alpha, 0.0, 1.0)) * 0.1
        header = ('ply\nformat binary_little_endian 1.0\nelement vertex %d\n'
                  'property float x\nproperty float y\nproperty float z\nproperty float timestamp\n'
                  'end_header\n' % out.shape[0]).encode('ascii')
        with open(os.path.join(dst, 'frame_%04d.ply' % i), 'wb') as f:
            f.write(header)
            f.write(out.tobytes())
    print('[convert] %d scans -> %s' % (len(files), dst))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
