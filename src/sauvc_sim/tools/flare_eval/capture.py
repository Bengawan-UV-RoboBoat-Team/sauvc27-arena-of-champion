#!/usr/bin/env python3
"""Rekam dataset kamera depan Gazebo untuk evaluasi detektor flare (lihat README.md).

Pose semua prop dibaca dari Gazebo (/world/<world>/pose/info) dan disimpan ke objects.json.
AUV di-teleport (set_pose) ke pose acak di sekitar tiap target (flare + pengecoh), lalu gambar
/camera/front/image_raw berikutnya disimpan bersama pose ground truth AUV (/sim/ground_truth/odom).

Pakai (sim.launch.py world:=sauvc_arena.sdf sudah jalan, ROS_DOMAIN_ID & GZ_PARTITION sama):
    python3 capture.py <out_dir> [seed] [skala jumlah gambar, 1.0 = ~575]
"""
import json
import math
import os
import random
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from gz.msgs10.pose_v_pb2 import Pose_V

from scene import CAM_OFFSET, objects_from_models

WORLD = 'sauvc_arena'
PROPS = ('flare_', 'nav_gate', 'orange_flare', 'drum_', 'qual_gate')


def floor_z(x):
    return -2.0 if x >= 19.3 else -1.4 - 0.6 * max(0.0, x - 1.8) / 17.5


def quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class Grabber(Node):
    def __init__(self):
        super().__init__('flare_capture')
        self.lock = threading.Lock()
        self.img, self.img_n = None, 0
        self.odom = None
        self.create_subscription(Image, '/camera/front/image_raw', self.on_img, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_odom, qos_profile_sensor_data)

    def on_img(self, msg):
        with self.lock:
            self.img, self.img_n = msg, self.img_n + 1
            self.img_odom = self.odom

    def on_odom(self, msg):
        self.odom = msg


def sample_pose(rng, target, objects):
    """Pose kamera acak yang melihat ke arah target (atau sengaja ke samping)."""
    tx, ty = target['x'], target['y']
    tz = 0.5 * (target['z0'] + target['z1'])
    for _ in range(200):
        d = rng.choice([rng.uniform(0.8, 3.0), rng.uniform(3.0, 6.0), rng.uniform(6.0, 11.0)])
        az = rng.uniform(-math.pi, math.pi)
        cx, cy = tx + d * math.cos(az), ty + d * math.sin(az)
        if not (19.6 < cx < 49.6 and -12.2 < cy < 12.2):
            continue
        cz = rng.uniform(-1.65, -0.35)
        if cz < floor_z(cx) + 0.35:
            continue
        if any(math.hypot(cx - o['x'], cy - o['y']) < o.get('keepout', 0.5) for o in objects):
            continue
        yaw_to = math.atan2(ty - cy, tx - cx)
        off = math.radians(rng.uniform(-22, 22)) if rng.random() < 0.85 else \
            math.radians(rng.choice([-1, 1]) * rng.uniform(35, 120))
        yaw = yaw_to + off
        # pitch: kira-kira mengarah ke tengah tinggi target, + acak
        pitch_to = -math.atan2(tz - cz, d)            # pitch ROS + = hidung ke bawah
        pitch = 0.4 * pitch_to + math.radians(rng.uniform(-6, 6))
        roll = math.radians(rng.uniform(-4, 4))
        return cx, cy, cz, roll, pitch, yaw
    return None


def main():
    out = sys.argv[1]
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    scale = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    os.makedirs(out, exist_ok=True)
    rng = random.Random(seed)

    gz = GzNode()
    models = {}

    def on_pose(msg):
        for p in msg.pose:
            if p.name.startswith(PROPS) and p.name not in models and (p.position.x or p.position.y):
                yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
                models[p.name] = [p.position.x, p.position.y, p.position.z, yaw]
    gz.subscribe(Pose_V, f'/world/{WORLD}/pose/info', on_pose)
    time.sleep(3)
    if not any(k.startswith('flare_') for k in models):
        sys.exit('pose prop tidak terbaca dari Gazebo (GZ_PARTITION sama dengan sim?)')
    with open(os.path.join(out, 'objects.json'), 'w') as f:
        json.dump(models, f, indent=1)
    objects = objects_from_models(models)
    print('prop:', ', '.join(sorted(models)), flush=True)

    plan = []
    counts = {'flare_red': 110, 'flare_yellow': 110, 'flare_blue': 110, 'gate_red': 50,
              'gate_green': 25, 'orange_flare': 45, 'drum_blue': 30, 'drum_red_1': 15,
              'drum_red_2': 15, 'drum_red_3': 15, 'lane': 50}
    for o in objects:
        n = counts.get(o['name'], 0)
        plan += [o] * int(round(n * scale))
    for _ in range(int(round(counts['lane'] * scale))):   # lane biru / arena kosong
        plan.append({'name': 'lane', 'x': rng.uniform(22, 48), 'y': rng.choice([-8.75, -6.25, -3.75, -1.25, 1.25, 3.75, 6.25, 8.75]) + rng.uniform(-0.3, 0.3),
                     'z0': -2.0, 'z1': -2.0})
    rng.shuffle(plan)

    rclpy.init()
    g = Grabber()
    threading.Thread(target=rclpy.spin, args=(g,), daemon=True).start()
    t_wait = time.time()
    while g.img is None or g.odom is None:
        if time.time() - t_wait > 30:
            sys.exit('tidak ada gambar / odom')
        time.sleep(0.1)

    meta = []
    for i, target in enumerate(plan):
        s = sample_pose(rng, target, objects)
        if s is None:
            continue
        cx, cy, cz, roll, pitch, yaw = s
        R = rot(roll, pitch, yaw)
        bx, by, bz = np.array([cx, cy, cz]) - R @ np.array(CAM_OFFSET)
        req = Pose()
        req.name = 'sauvc_auv'
        req.position.x, req.position.y, req.position.z = float(bx), float(by), float(bz)
        q = quat(roll, pitch, yaw)
        req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w = q
        ok, rep = gz.request(f'/world/{WORLD}/set_pose', req, Pose, Boolean, 2000)
        if not ok:
            print('set_pose gagal', file=sys.stderr)
            continue
        time.sleep(0.25)
        with g.lock:
            n0 = g.img_n
        t0 = time.time()
        while True:          # tunggu 2 frame baru: yang pertama bisa masih dirender sebelum teleport
            with g.lock:
                if g.img_n >= n0 + 2:
                    msg, od = g.img, g.img_odom
                    break
            if time.time() - t0 > 5:
                msg = None
                break
            time.sleep(0.01)
        if msg is None or od is None:
            continue
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        name = f'{i:04d}.png'
        cv2.imwrite(os.path.join(out, name), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        p, o = od.pose.pose.position, od.pose.pose.orientation
        meta.append({'file': name, 'target': target['name'],
                     'pos': [p.x, p.y, p.z], 'quat': [o.x, o.y, o.z, o.w],
                     'cmd': [cx, cy, cz, roll, pitch, yaw]})
        if len(meta) % 50 == 0:
            print(len(meta), 'gambar', flush=True)
            with open(os.path.join(out, 'meta.json'), 'w') as f:
                json.dump(meta, f)
    with open(os.path.join(out, 'meta.json'), 'w') as f:
        json.dump(meta, f)
    print('selesai', len(meta), flush=True)
    os._exit(0)     # thread spin ROS masih jalan; keluar langsung (rclpy.shutdown di sini abort)


if __name__ == '__main__':
    main()
