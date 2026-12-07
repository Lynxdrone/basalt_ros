#!/usr/bin/env python3
"""Put the Kalibr camera-IMU calibration of one ZED X into the real-rig Basalt calibrations.

Same rule as the existing config/<res>/zedx_*_calib_zed_real.json entries (rectified images):
  - both cameras of the ZED get one rotation, the mean of the two Kalibr rotations
  - the ZED centre is the mean of the two Kalibr camera positions, and the two cameras sit at
    -/+ baseline/2 along the x axis of that rotation (baseline = Kalibr camera distance)
  - intrinsics stay the ZED factory values of the rectified camera_info (already in the files), unless
    --intrinsics fx,cx,cy gives the camera_info of a ZED whose rectification changed (fx = fy, both images)
  - --baseline [m] (camera_info -Tx / fx) replaces the Kalibr camera distance: the rectified images have the
    camera_info baseline, Kalibr's estimate is a few mm off
  - the ZED time offset is the mean of the two Kalibr timeshift_cam_imu (t_imu = t_cam + shift);
    cam_time_offset_ns of each file = mean over its ZEDs (PAIR_TIME_OFFSET_NS, also to update in
    launch/vio_composed_zedx_real.launch.py)

    python3 zed_pair_from_kalibr.py --arm left --res svga \\
        --camchain .../left_cameras_imu_2026-11-30-camchain-imucam.yaml \\
        --offsets front=3051634,rear=3457916
"""
import argparse
import json
import os
import re

import numpy as np
import yaml

ARMS = ('front', 'rear', 'left', 'right')
FILES = {'zedx_front_calib_zed_real.json': ('front',),
         'zedx_2stereo_calib_zed_real.json': ('front', 'rear'),
         'zedx_3stereo_calib_zed_real.json': ('front', 'rear', 'left'),
         'zedx_4stereo_calib_zed_real.json': ARMS}


def quat(r):
    """(qx, qy, qz, qw) of a rotation matrix, qw >= 0."""
    w = np.sqrt(max(0.0, 1 + np.trace(r))) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def matrix(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def zed_pair(camchain, baseline=None):
    """T_imu_cam of the left and right camera (shared rotation) and the mean time offset [ns]."""
    with open(camchain) as f:
        k = yaml.safe_load(f)
    T = [np.linalg.inv(np.array(k[c]['T_cam_imu'], dtype=float)) for c in ('cam0', 'cam1')]
    qs = []
    for t in T:
        u, _, vt = np.linalg.svd(t[:3, :3])
        qs.append(quat(u @ vt))
    if qs[0] @ qs[1] < 0:
        qs[1] = -qs[1]
    q = (qs[0] + qs[1]) / np.linalg.norm(qs[0] + qs[1])
    centre = (T[0][:3, 3] + T[1][:3, 3]) / 2
    half = matrix(q)[:, 0] * (baseline or np.linalg.norm(T[1][:3, 3] - T[0][:3, 3])) / 2
    poses = [dict(zip(('px', 'py', 'pz', 'qx', 'qy', 'qz', 'qw'), [*map(float, p), *map(float, q)]))
             for p in (centre - half, centre + half)]
    offset = round(np.mean([k[c]['timeshift_cam_imu'] for c in ('cam0', 'cam1')]) * 1e9)
    return poses, offset


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--arm', required=True, choices=ARMS)
    ap.add_argument('--camchain', required=True, help='Kalibr <arm>_cameras_imu...-camchain-imucam.yaml')
    ap.add_argument('--res', default='svga')
    ap.add_argument('--offsets', default='', help='time offsets [ns] of the other ZEDs, e.g. '
                    'front=3051634,rear=3457916 (ZEDs not given are left out of the file mean)')
    ap.add_argument('--intrinsics', help='fx,cx,cy of the rectified camera_info (both images, fy = fx)')
    ap.add_argument('--baseline', type=float, help='stereo baseline [m] of the camera_info (-Tx / fx)')
    args = ap.parse_args()
    poses, offset = zed_pair(args.camchain, args.baseline)
    offsets = {a: int(v) for a, v in (i.split('=') for i in args.offsets.split(',') if i)}
    offsets[args.arm] = offset
    print(f'{args.arm}: time offset {offset} ns, baseline '
          f'{np.linalg.norm(np.subtract(*[[p[c] for c in ("px", "py", "pz")] for p in poses])):.5f} m')
    for name, arms in FILES.items():
        if args.arm not in arms:
            continue
        path = os.path.join(here, '..', 'config', args.res, name)
        with open(path) as f:
            calib = json.load(f)
        v = calib['value0']
        i = 2 * arms.index(args.arm)
        v['T_imu_cam'][i:i + 2] = poses
        if args.intrinsics:
            fx, cx, cy = map(float, args.intrinsics.split(','))
            for cam in v['intrinsics'][i:i + 2]:
                cam['intrinsics'].update(fx=fx, fy=fx, cx=cx, cy=cy)
        known = [offsets[a] for a in arms if a in offsets]
        v['cam_time_offset_ns'] = round(sum(known) / len(known))
        text = json.dumps(calib, indent=4)
        # IMU noise vectors on one line, as in the original files
        text = re.sub(r'("\w+_std": )\[\s*([^\]]*?)\s*\]',
                      lambda m: m.group(1) + '[' + ', '.join(x.strip() for x in m.group(2).split(',')) + ']', text)
        with open(path, 'w') as f:
            f.write(text + '\n')
        print(f'{os.path.normpath(path)}: cameras {i},{i + 1}, cam_time_offset_ns {v["cam_time_offset_ns"]}')


if __name__ == '__main__':
    main()
