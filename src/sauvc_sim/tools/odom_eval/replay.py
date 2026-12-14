#!/usr/bin/env python3
"""Replay optical flow (localization/flow.py repo AUV) dari bag, bandingkan per frame dengan ground truth.

Skala = perpindahan flow yang searah perpindahan kamera sebenarnya / panjang perpindahan sebenarnya
(1.0 = tepat). Opsi --gt-att / --gt-z memakai attitude / z ground truth untuk memisahkan sumber error.

Pakai: python3 replay.py <bag> [--rate 15] [--gt-att] [--gt-z] [--scale 0.5] [--win 21] [--levels 3]
"""
import argparse
import os
import sys

import numpy as np

from bagread import read, stamp

AUV = os.path.expanduser(os.environ.get('SAUVC_WIN', '~/sauvc-27-win'))
sys.path.insert(0, os.path.join(AUV, 'sauvc_ws/src/localization'))
sys.path.insert(0, os.path.join(AUV, 'sauvc_ws/src/vision'))
from localization.flow import FlowParams, FlowTracker, mount_rotation  # noqa: E402
from localization.localization_node import quat_to_R, slerp, to_image  # noqa: E402
from vision.geometry import FlatPortCamera  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('bag')
ap.add_argument('--rate', type=float, default=15.0)
ap.add_argument('--gt-att', action='store_true')
ap.add_argument('--gt-z', action='store_true')
ap.add_argument('--scale', type=float, default=0.5)
ap.add_argument('--win', type=int, default=21)
ap.add_argument('--levels', type=int, default=3)
ap.add_argument('--floor', type=float, default=-2.0)
a = ap.parse_args()

d = read(a.bag, ['/sim/ground_truth/odom', '/mavros/imu/data', '/mavros/global_position/rel_alt',
                 '/camera/bottom/image_raw', '/mavros/state'])
gt = [(stamp(m), m.pose.pose) for _, m in d['/sim/ground_truth/odom']]
gt_t = np.array([g[0] for g in gt])
imu = [(t, m.orientation) for t, m in d['/mavros/imu/data']]      # waktu bag (stamp MAVROS = waktu dinding)
imu_t = np.array([i[0] for i in imu])
dep_t = np.array([t for t, _ in d['/mavros/global_position/rel_alt']])
dep_v = np.array([m.data for _, m in d['/mavros/global_position/rel_alt']])
t_arm = next((t for t, m in d['/mavros/state'] if m.armed), dep_t[0])
surf = -dep_v[dep_t <= t_arm][-1] if (dep_t <= t_arm).any() else -dep_v[0]
q4 = lambda o: (o.x, o.y, o.z, o.w)  # noqa: E731


def gt_at(t):
    i = int(np.clip(np.searchsorted(gt_t, t), 1, len(gt) - 1))
    (t0, p0), (t1, p1) = gt[i - 1], gt[i]
    k = (t - t0) / (t1 - t0)
    pa, pb = p0.position, p1.position
    pos = np.array([pa.x + k * (pb.x - pa.x), pa.y + k * (pb.y - pa.y), pa.z + k * (pb.z - pa.z)])
    return pos, slerp(q4(p0.orientation), q4(p1.orientation), k)


def imu_at(t):
    i = int(np.clip(np.searchsorted(imu_t, t), 1, len(imu) - 1))
    (t0, o0), (t1, o1) = imu[i - 1], imu[i]
    return slerp(q4(o0), q4(o1), float(np.clip((t - t0) / (t1 - t0), 0, 1)))


cam = FlatPortCamera()
M = mount_rotation('+x')
off = np.array([0.10, 0.0, -0.255])
tr = FlowTracker(cam, FlowParams(scale=a.scale, win=a.win, levels=a.levels))
last, rows = None, []
for _, m in d['/camera/bottom/image_raw']:
    t = stamp(m)
    if t < t_arm or (last is not None and t - last[0] < 0.9 / a.rate):
        continue
    pg, qg = gt_at(t)
    Rb = quat_to_R(*(qg if a.gt_att else imu_at(t)))
    z = pg[2] if a.gt_z else -(-np.interp(t, dep_t, dep_v) - surf)
    h = z + (Rb @ off)[2] - a.floor
    res = tr.step(to_image(m), Rb @ M, h)
    cam_true = pg + quat_to_R(*qg) @ off
    if last is not None:
        true_d = (cam_true - last[1])[:2]
        rows.append((np.linalg.norm(true_d) / (t - last[0]), None if res is None else res.disp, true_d, h,
                     pg[2] - z))
    last = (t, cam_true)
mov = [r for r in rows if r[0] > 0.05]
ok = [r for r in mov if r[1] is not None]
sc = np.array([r[1] @ r[2] / (r[2] @ r[2]) for r in ok])
sp = np.array([r[0] for r in ok])
print(f'frame bergerak {len(mov)}, flow ada {len(ok)}; skala median {np.median(sc):.3f}; '
      f'z GT - z dipakai median {np.median([r[4] for r in rows]):+.3f} m')
for lo, hi in ((0.05, 0.3), (0.3, 0.7), (0.7, 1.2), (1.2, 3.0)):
    s = (sp >= lo) & (sp < hi)
    if s.any():
        print(f'  {lo:.2f}-{hi:.2f} m/s: n={s.sum():3d}  skala median {np.median(sc[s]):.3f}  '
              f'p10 {np.percentile(sc[s], 10):.3f}  p90 {np.percentile(sc[s], 90):.3f}')
est = sum(r[1] for r in ok)
true = sum(r[2] for r in mov)
print(f'total perpindahan: flow {np.round(est, 2)}  sebenarnya {np.round(true, 2)}  '
      f'(frame tanpa flow: {len(mov) - len(ok)})')
