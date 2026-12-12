"""Objek arena dari pose model Gazebo + proyeksi ke gambar kamera depan sim (/camera/front/image_raw).

objects_from_models(models): models = {nama model: [x, y, z, yaw]} (objects.json dari capture.py)
-> daftar objek berwarna (tiang / drum) dengan rentang tinggi dan jari-jari, untuk kotak ground truth.
Geometri disalin dari model.sdf masing-masing (flare 80 cm x 1.6 cm, tiang gate 4 cm, dst).
"""
import json
import math
import os

import numpy as np

CAM_OFFSET = (0.27, 0.0, 0.0)        # front_camera di base_link (models/sauvc_auv/model.sdf)
W, H = 640, 480
N_WATER = 1.333
HFOV_AIR = math.radians(70.42)       # = nodes/underwater_camera.py hfov_air_deg
F_OUT = (W / 2) / math.tan(HFOV_AIR / 2)
CX, CY = (W - 1) / 2, (H - 1) / 2
FLARES = ('flare_red', 'flare_yellow', 'flare_blue')


def _local(model, dx, dy):
    x, y, _, yaw = model
    return x + dx * math.cos(yaw) - dy * math.sin(yaw), y + dx * math.sin(yaw) + dy * math.cos(yaw)


def objects_from_models(models):
    objs = []
    for name, m in models.items():
        x, y, z, yaw = m
        if name in FLARES:
            objs.append({'name': name, 'label': name, 'x': x, 'y': y, 'z0': z + 0.025, 'z1': z + 0.80, 'r': 0.008})
        elif name == 'nav_gate':
            for side, dy, label in (('red', 0.73, 'gate_red'), ('green', -0.73, 'gate_green')):
                px, py = _local(m, 0.0, dy)
                objs.append({'name': label, 'label': label, 'x': px, 'y': py, 'z0': z + 0.04, 'z1': z + 1.54, 'r': 0.02})
        elif name == 'orange_flare':
            objs.append({'name': name, 'label': name, 'x': x, 'y': y, 'z0': z + 0.06, 'z1': z + 1.38, 'r': 0.075,
                         'keepout': 0.6})
        elif name.startswith('drum_'):
            label = 'drum_blue' if name.startswith('drum_blue') else 'drum_red'
            objs.append({'name': name, 'label': label, 'x': x, 'y': y, 'z0': z, 'z1': z + 0.295, 'r': 0.3,
                         'keepout': 0.8})
        elif name.startswith('qual_gate'):
            for side, dy in (('a', 0.73), ('b', -0.73)):
                px, py = _local(m, 0.0, dy)
                objs.append({'name': f'{name}{side}', 'label': 'qual_gate', 'x': px, 'y': py,
                             'z0': z - 1.0, 'z1': z, 'r': 0.02})
    return objs


def load_objects(dataset):
    with open(os.path.join(dataset, 'objects.json')) as f:
        return objects_from_models(json.load(f))


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Camera:
    """Kamera depan dari pose base_link ground truth, dengan pembiasan jendela datar (Snell)."""

    def __init__(self, pos, q):
        self.R = quat_to_R(q)
        self.c = np.array(pos) + self.R @ np.array(CAM_OFFSET)

    def project(self, p):
        """Titik world -> (u, v) piksel, None kalau di belakang kamera / di luar jendela."""
        x, y, z = self.R.T @ (np.asarray(p, float) - self.c)
        if x <= 0.05:
            return None
        a, b = -y / x, -z / x                    # tan komponen (kanan, bawah)
        tan_w = math.hypot(a, b)
        if tan_w == 0:
            return CX, CY
        sin_a = N_WATER * math.sin(math.atan(tan_w))
        if sin_a >= 1:
            return None
        r = F_OUT * math.tan(math.asin(sin_a))
        return CX + r * a / tan_w, CY + r * b / tan_w

    def gt_box(self, obj):
        """((x0, y0, x1, y1), jarak horizontal) objek di gambar, atau None kalau tidak terlihat."""
        pts = []
        for z in np.linspace(obj['z0'], obj['z1'], 9):
            for dx, dy in ((obj['r'], 0), (-obj['r'], 0), (0, obj['r']), (0, -obj['r'])):
                uv = self.project((obj['x'] + dx, obj['y'] + dy, z))
                if uv is not None:
                    pts.append(uv)
        if not pts:
            return None
        u = [p[0] for p in pts]
        v = [p[1] for p in pts]
        box = (min(u), min(v), max(u), max(v))
        if box[2] < 0 or box[0] > W - 1 or box[3] < 0 or box[1] > H - 1:
            return None
        return box, math.hypot(obj['x'] - self.c[0], obj['y'] - self.c[1])
