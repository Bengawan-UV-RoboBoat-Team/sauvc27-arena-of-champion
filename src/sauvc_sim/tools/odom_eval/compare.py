#!/usr/bin/env python3
"""Bandingkan /localization/odom dengan /sim/ground_truth/odom dari bag run_video.sh.

Pakai: python3 compare.py <folder_output>/bag
Mulai dari saat arm (localization_node mereset x, y ke initial_xy). Waktu = waktu bag (sim).
"""
import math
import sys

import numpy as np

from bagread import read

d = read(sys.argv[1], ['/sim/ground_truth/odom', '/localization/odom', '/mavros/state'])


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def arr(lst):
    return np.array([(t, m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
                      yaw(m.pose.pose.orientation), m.pose.covariance[0]) for t, m in lst])


gt, lo = arr(d['/sim/ground_truth/odom']), arr(d['/localization/odom'])
t_arm = next((t for t, m in d['/mavros/state'] if m.armed), lo[0, 0]) + 0.5
lo = lo[lo[:, 0] >= t_arm]
g = np.stack([np.interp(lo[:, 0], gt[:, 0], gt[:, k]) for k in range(1, 5)], 1)
e = np.hypot(lo[:, 1] - g[:, 0], lo[:, 2] - g[:, 1])
dist = np.r_[0, np.cumsum(np.hypot(np.diff(g[:, 0]), np.diff(g[:, 1])))]
print(f'start GT ({g[0, 0]:.2f}, {g[0, 1]:.2f})  odom ({lo[0, 1]:.2f}, {lo[0, 2]:.2f})')
for frac in (0.25, 0.5, 0.75, 1.0):
    i = min(len(lo) - 1, int(frac * (len(lo) - 1)))
    print(f'  t+{lo[i, 0] - t_arm:5.1f}s  jalan {dist[i]:5.2f} m  GT ({g[i, 0]:6.2f},{g[i, 1]:6.2f})  '
          f'odom ({lo[i, 1]:6.2f},{lo[i, 2]:6.2f})  err {e[i]:.2f} m  sigma {math.sqrt(lo[i, 5]):.2f}')
print(f'err maks {e.max():.2f} m, akhir {e[-1]:.2f} m ({e[-1] / max(dist[-1], 1e-6) * 100:.1f}% dari {dist[-1]:.1f} m)')
ez = lo[:, 3] - g[:, 2]
eyaw = np.degrees(np.angle(np.exp(1j * (lo[:, 4] - g[:, 3]))))
print(f'z: odom - GT median {np.median(ez):+.3f} m; yaw err median {np.median(eyaw):+.2f}°, maks {np.abs(eyaw).max():.2f}°')
