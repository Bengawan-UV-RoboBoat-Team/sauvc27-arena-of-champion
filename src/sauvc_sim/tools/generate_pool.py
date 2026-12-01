#!/usr/bin/env python3
r"""Membuat models/sauvc_pool/model.sdf: kolam olimpiade 50 x 25 m arena SAUVC 2027.

Ubah ukuran di bagian KONSTANTA, lalu jalankan:
    python3 src/sauvc_sim/tools/generate_pool.py

Profil lantai sepanjang x (rulebook Figure 5, tampak samping):

    x = 0          1.8                         19.3                              50
        |-- 1.28 m --|\__ miring 17.5 m __                                    |
                                          \______________ 2.0 m _______________|

Koordinat model (frame kolam):
    x: 0 = dinding sisi dangkal (kiri), 50 = dinding sisi dalam (kanan)
    y: -12.5 .. +12.5 (lebar 25 m)
    z: 0 = permukaan air, lantai di z = -kedalaman
"""

import math
import os

# ---------------- KONSTANTA ----------------
LENGTH = 50.0          # panjang kolam (m)
WIDTH = 25.0           # lebar kolam (m)
SHALLOW_LEN = 1.8      # panjang bagian dangkal (m)
SHALLOW_DEPTH = 1.28   # kedalaman bagian dangkal (m)
SLOPE_LEN = 17.5       # panjang horizontal lantai miring (m)
DEEP_DEPTH = 2.0       # kedalaman main arena (m)
# bagian dalam = LENGTH - SHALLOW_LEN - SLOPE_LEN = 30.7 m

FLOOR_T = 0.2          # tebal lantai (m)
WALL_T = 0.3           # tebal dinding (m)
COPING = 0.3           # tinggi tepi kolam di atas permukaan air (m)
DECK_W = 5.0           # lebar lantai di sekeliling kolam (m)

# Garis lane di lantai (pola kolam olimpiade, seperti foto arena 2022):
# 8 garis di tengah lane 2.5 m, berhenti 2 m dari dinding ujung, diakhiri T 1 m.
LANE_YS = [-8.75, -6.25, -3.75, -1.25, 1.25, 3.75, 6.25, 8.75]
LANE_W = 0.25
LANE_END_GAP = 2.0
LANE_T_LEN = 1.0
LANE_LIFT = 0.003      # visual garis sedikit di atas lantai (hindari z-fighting)

FLOOR_RGB = '0.55 0.78 0.88'
WALL_RGB = '0.62 0.82 0.90'
LANE_RGB = '0.05 0.10 0.40'
DECK_RGB = '0.80 0.80 0.78'
WATER_RGB = '0.20 0.55 0.75'
# -------------------------------------------

DEEP_LEN = LENGTH - SHALLOW_LEN - SLOPE_LEN
X_SLOPE_START = SHALLOW_LEN
X_SLOPE_END = SHALLOW_LEN + SLOPE_LEN
DROP = DEEP_DEPTH - SHALLOW_DEPTH
PITCH = math.atan2(DROP, SLOPE_LEN)              # positif: +x turun ke -z
SLOPE_TRUE_LEN = math.hypot(SLOPE_LEN, DROP)


def floor_z(x):
    """Tinggi permukaan lantai (negatif) di posisi x."""
    if x <= X_SLOPE_START:
        return -SHALLOW_DEPTH
    if x >= X_SLOPE_END:
        return -DEEP_DEPTH
    return -SHALLOW_DEPTH - DROP * (x - X_SLOPE_START) / SLOPE_LEN


def f(v):
    return f'{v:.6f}'.rstrip('0').rstrip('.') if abs(v) > 1e-9 else '0'


def material(rgb, extra=''):
    return (f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular>{extra}</material>')


def box(name, pose, size, rgb, collision=True):
    p = ' '.join(f(v) for v in pose)
    s = ' '.join(f(v) for v in size)
    out = []
    if collision:
        out.append(f'      <collision name="{name}_c"><pose>{p}</pose>'
                   f'<geometry><box><size>{s}</size></box></geometry></collision>')
    out.append(f'      <visual name="{name}_v"><pose>{p}</pose>'
               f'<geometry><box><size>{s}</size></box></geometry>{material(rgb)}</visual>')
    return out


def build():
    parts = []

    # --- Lantai ---
    parts.append('      <!-- Lantai: dangkal 1.28 m, miring, dalam 2 m -->')
    parts += box('floor_shallow',
                 (SHALLOW_LEN / 2, 0, -SHALLOW_DEPTH - FLOOR_T / 2, 0, 0, 0),
                 (SHALLOW_LEN, WIDTH, FLOOR_T), FLOOR_RGB)
    # Lantai miring: sisi atas box tepat menyambung (1.8, -1.28) ke (19.3, -2.0).
    top_cx = (X_SLOPE_START + X_SLOPE_END) / 2
    top_cz = -(SHALLOW_DEPTH + DEEP_DEPTH) / 2
    cx = top_cx - (FLOOR_T / 2) * math.sin(PITCH)
    cz = top_cz - (FLOOR_T / 2) * math.cos(PITCH)
    parts += box('floor_slope', (cx, 0, cz, 0, PITCH, 0),
                 (SLOPE_TRUE_LEN, WIDTH, FLOOR_T), FLOOR_RGB)
    parts += box('floor_deep',
                 (X_SLOPE_END + DEEP_LEN / 2, 0, -DEEP_DEPTH - FLOOR_T / 2, 0, 0, 0),
                 (DEEP_LEN, WIDTH, FLOOR_T), FLOOR_RGB)

    # --- Dinding (sisi dalam di x = 0, x = LENGTH, y = +-WIDTH/2) ---
    parts.append('      <!-- Dinding, dari bawah lantai sampai tepi kolam -->')
    bottom = -DEEP_DEPTH - FLOOR_T
    h = COPING - bottom
    zc = (COPING + bottom) / 2
    parts += box('wall_shallow', (-WALL_T / 2, 0, zc, 0, 0, 0),
                 (WALL_T, WIDTH + 2 * WALL_T, h), WALL_RGB)
    parts += box('wall_deep', (LENGTH + WALL_T / 2, 0, zc, 0, 0, 0),
                 (WALL_T, WIDTH + 2 * WALL_T, h), WALL_RGB)
    parts += box('wall_left', (LENGTH / 2, WIDTH / 2 + WALL_T / 2, zc, 0, 0, 0),
                 (LENGTH, WALL_T, h), WALL_RGB)
    parts += box('wall_right', (LENGTH / 2, -WIDTH / 2 - WALL_T / 2, zc, 0, 0, 0),
                 (LENGTH, WALL_T, h), WALL_RGB)

    # --- Lantai sekitar kolam (deck) ---
    parts.append('      <!-- Lantai di sekeliling kolam -->')
    dz = COPING - 0.05
    outer_l = LENGTH + 2 * (WALL_T + DECK_W)
    parts += box('deck_shallow', (-WALL_T - DECK_W / 2, 0, dz, 0, 0, 0),
                 (DECK_W, WIDTH + 2 * WALL_T, 0.1), DECK_RGB)
    parts += box('deck_deep', (LENGTH + WALL_T + DECK_W / 2, 0, dz, 0, 0, 0),
                 (DECK_W, WIDTH + 2 * WALL_T, 0.1), DECK_RGB)
    parts += box('deck_left', (LENGTH / 2, WIDTH / 2 + WALL_T + DECK_W / 2, dz, 0, 0, 0),
                 (outer_l, DECK_W, 0.1), DECK_RGB)
    parts += box('deck_right', (LENGTH / 2, -WIDTH / 2 - WALL_T - DECK_W / 2, dz, 0, 0, 0),
                 (outer_l, DECK_W, 0.1), DECK_RGB)

    # --- Garis lane (visual saja), mengikuti profil lantai ---
    parts.append('      <!-- Garis lane di lantai (visual saja) -->')
    x0 = LANE_END_GAP
    x1 = LENGTH - LANE_END_GAP
    for i, y in enumerate(LANE_YS, start=1):
        # segmen di lantai miring (atau dangkal, kalau x0 < awal miring)
        segs = []
        if x0 < X_SLOPE_START:
            segs.append((x0, X_SLOPE_START, 0.0))
        a = max(x0, X_SLOPE_START)
        if a < X_SLOPE_END:
            segs.append((a, min(x1, X_SLOPE_END), PITCH))
        if x1 > X_SLOPE_END:
            segs.append((max(x0, X_SLOPE_END), x1, 0.0))
        for j, (sa, sb, pitch) in enumerate(segs):
            mx = (sa + sb) / 2
            length = (sb - sa) / math.cos(pitch)
            parts += box(f'lane{i}_s{j}', (mx, y, floor_z(mx) + LANE_LIFT, 0, pitch, 0),
                         (length, LANE_W, 0.002), LANE_RGB, collision=False)
        for k, xe in enumerate((x0, x1)):
            pitch = PITCH if X_SLOPE_START < xe < X_SLOPE_END else 0.0
            parts += box(f'lane{i}_t{k}', (xe, y, floor_z(xe) + LANE_LIFT * 2, 0, pitch, 0),
                         (LANE_W, LANE_T_LEN, 0.002), LANE_RGB, collision=False)

    # --- Permukaan air ---
    parts.append('      <!-- Permukaan air: visual saja, tanpa collision -->')
    parts.append(
        f'      <visual name="water_surface"><pose>{f(LENGTH / 2)} 0 0 0 0 0</pose>'
        '<cast_shadows>false</cast_shadows><transparency>0.6</transparency>'
        f'<geometry><plane><normal>0 0 1</normal><size>{f(LENGTH)} {f(WIDTH)}</size></plane></geometry>'
        f'{material(WATER_RGB)}</visual>')

    body = '\n'.join(parts)
    return f'''<?xml version="1.0"?>
<!--
  DIBUAT OTOMATIS oleh tools/generate_pool.py. Jangan edit langsung; ubah konstanta
  di skrip lalu jalankan ulang.

  Kolam olimpiade {f(LENGTH)} x {f(WIDTH)} m, arena SAUVC 2027 (rulebook bagian 8, Figure 5).
    x 0 .. {f(X_SLOPE_START)}      : dangkal, kedalaman {f(SHALLOW_DEPTH)} m
    x {f(X_SLOPE_START)} .. {f(X_SLOPE_END)}   : lantai miring {f(SLOPE_LEN)} m ({f(SHALLOW_DEPTH)} -> {f(DEEP_DEPTH)} m, {math.degrees(PITCH):.2f} derajat)
    x {f(X_SLOPE_END)} .. {f(LENGTH)}    : main arena, kedalaman {f(DEEP_DEPTH)} m ({f(DEEP_LEN)} m)
  Frame model: x sepanjang kolam dari dinding dangkal, y lebar (-{f(WIDTH / 2)}..{f(WIDTH / 2)}),
  z = 0 permukaan air.
-->
<sdf version="1.9">
  <model name="sauvc_pool">
    <static>true</static>
    <link name="link">
{body}
    </link>
  </model>
</sdf>
'''


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    out_dir = os.path.join(here, '..', 'models', 'sauvc_pool')
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'model.sdf'), 'w') as fh:
        fh.write(build())
    with open(os.path.join(out_dir, 'model.config'), 'w') as fh:
        fh.write('''<?xml version="1.0"?>
<model>
  <name>sauvc_pool</name>
  <version>0.1</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Kolam olimpiade 50 x 25 m arena SAUVC 2027, lantai 1.28 m -> 2 m. Dibuat oleh tools/generate_pool.py.</description>
</model>
''')
    print('ditulis:', os.path.normpath(out_dir))


if __name__ == '__main__':
    main()
