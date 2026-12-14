#!/usr/bin/env python3
"""Uji flare_mapper (repo AUV, package localization) di Gazebo tanpa SITL / joystick.

AUV di-teleport bertahap menyusuri 3 lane (y = 0, 5, 9.5; x 21..46) sambil menoleh ±20°, lalu
/flares/map dibandingkan dengan pose flare dari Gazebo. Yang harus sudah jalan (ROS_DOMAIN_ID dan
GZ_PARTITION sama): sim.launch.py world:=sauvc_arena.sdf, vision_node, dan
flare_mapper -p odom_topic:=/sim/ground_truth/odom -p use_sim_time:=true. Lihat README.md.

Pakai: python3 sweep_map.py [kecepatan m/s, default 0.5]
Lama: set_pose + render membuat sapuan ~3x lebih lambat dari kecepatan nominal (~8 menit di 0.5).
"""
import math, sys, threading, time
import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from interfaces.msg import ObjectMap
from rclpy.node import Node

WORLD = 'sauvc_arena'
def quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2); cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)

gz = GzNode(); gt = {}
def on_pose(msg):
    for p in msg.pose:
        if p.name.startswith('flare_') and p.name not in gt:
            gt[p.name] = (p.position.x, p.position.y)
gz.subscribe(Pose_V, f'/world/{WORLD}/pose/info', on_pose)

rclpy.init(); node = Node('sweep'); last = {}
def on_map(m):
    last['m'] = m
node.create_subscription(ObjectMap, '/flares/map', on_map, 10)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

lanes = [(0.0, 21, 46), (5.0, 46, 21), (9.5, 21, 46)]   # (y, x dari, x ke)
speed, rate = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5, 10.0
z = -1.0; t = 0.0; fails = 0
def step(x, y, yaw):
    global t, fails
    r = Pose(); r.name = 'sauvc_auv'
    r.position.x, r.position.y = x, y
    r.position.z = z + 0.15 * math.sin(0.3 * t)
    pitch = math.radians(3) * math.sin(0.5 * t); roll = math.radians(2) * math.sin(0.7 * t)
    r.orientation.x, r.orientation.y, r.orientation.z, r.orientation.w = quat(roll, pitch, yaw)
    ok, _ = gz.request(f'/world/{WORLD}/set_pose', r, Pose, Boolean, 1000)
    fails += not ok; t += 1 / rate; time.sleep(1 / rate)
t0 = time.time()
for y, xa, xb in lanes:
    d = 1 if xb > xa else -1; base = 0.0 if d > 0 else math.pi
    n = int(abs(xb - xa) / (speed / rate))
    for i in range(n):
        x = xa + d * i * speed / rate
        step(x, y, base + math.radians(20) * math.sin(0.25 * t))   # menoleh ±20°
    for k in range(20):                                           # putar di ujung lane
        step(xb, y, base + math.pi / 2 * (k / 20) * (1 if d > 0 else -1))
time.sleep(2)
print(f'sapuan {time.time()-t0:.0f} s, set_pose gagal {fails}')
print('GT:', {k: (round(v[0], 2), round(v[1], 2)) for k, v in gt.items()})
m = last.get('m')
if m is None: sys.exit('tidak ada /flares/map')
for o in m.objects:
    g = gt.get(o.label)
    err = math.hypot(o.x - g[0], o.y - g[1]) if g else float('nan')
    print(f'{o.label:13s} peta ({o.x:6.2f}, {o.y:6.2f})  GT ({g[0]:6.2f}, {g[1]:6.2f})  error {err:.3f} m  '
          f'sigma {math.sqrt(max(o.cov_xx, o.cov_yy)):.3f}  n={o.n_obs}')
missing = set(gt) - {o.label for o in m.objects}
if missing: print('tidak masuk peta:', missing)
import os; os._exit(0)
