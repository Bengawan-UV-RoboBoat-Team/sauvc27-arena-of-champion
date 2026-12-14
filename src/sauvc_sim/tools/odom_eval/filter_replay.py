#!/usr/bin/env python3
"""Replay filter x, y (localization/odom_filter.py) dari /localization/flow di bag, dengan parameter lain.

Pakai: python3 filter_replay.py <bag> [--sigma-acc 0.3] [--tau 3] [--gate 50] [--max-reject 0]
Kecepatan flow (base_link) diputar dengan yaw /localization/odom terdekat. Dibandingkan dengan ground truth.
"""
import argparse
import math
import os
import sys

import numpy as np

from bagread import read, stamp

AUV = os.path.expanduser(os.environ.get('SAUVC_WIN', '~/sauvc-27-win'))
sys.path.insert(0, os.path.join(AUV, 'sauvc_ws/src/localization'))
from localization.odom_filter import XYFilter  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('bag')
ap.add_argument('--sigma-acc', type=float, default=0.3)
ap.add_argument('--tau', type=float, default=3.0)
ap.add_argument('--gate', type=float, default=50.0)
ap.add_argument('--max-reject', type=int, default=0, help='terima paksa setelah sekian tolak berturut (0 = tidak)')
ap.add_argument('--min-var', type=float, default=0.0004)
a = ap.parse_args()
d = read(a.bag, ['/localization/flow', '/localization/odom', '/sim/ground_truth/odom', '/mavros/state'])
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))  # noqa: E731
od = np.array([(t, yaw(m.pose.pose.orientation)) for t, m in d['/localization/odom']])
gt = np.array([(t, m.pose.pose.position.x, m.pose.pose.position.y) for t, m in d['/sim/ground_truth/odom']])
t_arm = next(t for t, m in d['/mavros/state'] if m.armed) + 0.5
x0 = (np.interp(t_arm, gt[:, 0], gt[:, 1]), np.interp(t_arm, gt[:, 0], gt[:, 2]))
f = XYFilter(*x0, sigma_acc=a.sigma_acc, tau=a.tau)
f.predict(t_arm)
rej = run = 0
err = []
for tb, m in d['/localization/flow']:
    t = stamp(m)
    if t < t_arm:
        continue
    ps = yaw_t = od[min(np.searchsorted(od[:, 0], tb), len(od) - 1), 1]
    c, s = math.cos(yaw_t), math.sin(yaw_t)
    vb = m.twist.twist.linear
    v = (c * vb.x - s * vb.y, s * vb.x + c * vb.y)
    cv = m.twist.covariance
    Rb = np.array([[cv[0], cv[1]], [cv[6], cv[7]]])
    Rr = np.array([[c, -s], [s, c]])
    R = Rr @ Rb @ Rr.T
    ok = f.update_velocity(v, R, t, a.gate if not (a.max_reject and run >= a.max_reject) else None)
    run = 0 if ok else run + 1
    rej += not ok
    g = (np.interp(tb, gt[:, 0], gt[:, 1]), np.interp(tb, gt[:, 0], gt[:, 2]))
    err.append((t - t_arm, math.hypot(f.x[0] - g[0], f.x[1] - g[1])))
    del ps
e = np.array(err)
print(f'sigma_acc {a.sigma_acc} tau {a.tau} gate {a.gate} max_reject {a.max_reject}: tolak {rej}/{len(e)}, '
      f'err maks {e[:, 1].max():.2f} m, akhir {e[-1, 1]:.2f} m, rata-rata {e[:, 1].mean():.2f} m')
