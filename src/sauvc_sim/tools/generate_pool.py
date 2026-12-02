#!/usr/bin/env python3
r"""Membuat model kolam arena SAUVC 2027 (50 x 25 m) dan air di atasnya:
    models/sauvc_pool/      kolam: lantai, dinding, deck, garis lane (dengan collision)
    models/sauvc_water/     permukaan air polos (efek air MATI)
    models/sauvc_water_fx/  air realistis (efek air NYALA): permukaan beriak, ubin, kaustik,
                            kabut air. Shader GLSL di sauvc_water_fx/materials/programs/
                            ditulis tangan, bukan dibuat skrip ini.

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

# --- Efek air (model sauvc_water_fx) ---
# Warna dalam sRGB (0..1), seperti color picker biasa.
SUN_DIR = '-0.3 0.2 -0.9'            # samakan dengan <direction> light "sun" di world
SUN_COLOR = '1.0 0.97 0.9'
AMBIENT = '0.35 0.42 0.48'
SKY_ZENITH = '0.30 0.55 0.88'
SKY_HORIZON = '0.78 0.87 0.95'
WATER_SCATTER = '0.16 0.52 0.62'     # warna air kolam di kejauhan (biru kehijauan)
WATER_EXTINCTION = '0.30 0.075 0.065'  # redaman per meter R G B; makin besar makin keruh
RIPPLE = 0.045                       # kemiringan riak permukaan; 0 = air diam
CAUSTIC_STRENGTH = 1.0
CAUSTIC_SCALE = 2.4                  # sel kaustik per meter
TILE_RGB = '0.62 0.82 0.90'
GROUT_RGB = '0.85 0.90 0.90'
TILE_SIZE = 0.25
GROUT_W = 0.008
FX_LIFT = 0.006                      # lapisan efek di atas lantai/dinding asli (di atas garis lane)
FX_T = 0.004                         # tebal lapisan efek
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
  z = 0 permukaan air. Permukaan air ada di model sauvc_water / sauvc_water_fx.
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


def surface_plane(name, normal_z, extra=''):
    """Bidang permukaan air z = 0 seluas kolam. normal_z = 1 (hadap atas) atau -1."""
    return (f'      <visual name="{name}"><pose>{f(LENGTH / 2)} 0 0 0 0 0</pose>'
            '<cast_shadows>false</cast_shadows>'
            f'<geometry><plane><normal>0 0 {normal_z}</normal>'
            f'<size>{f(LENGTH)} {f(WIDTH)}</size></plane></geometry>{extra}')


def build_water():
    return f'''<?xml version="1.0"?>
<!--
  DIBUAT OTOMATIS oleh tools/generate_pool.py. Permukaan air polos (efek air MATI).
  Versi realistis: model sauvc_water_fx. Pilih lewat launch arg water_fx atau
  scripts/water_fx.sh.
-->
<sdf version="1.9">
  <model name="sauvc_water">
    <static>true</static>
    <link name="link">
{surface_plane('water_surface', 1, '<transparency>0.6</transparency>' + material(WATER_RGB))}</visual>
    </link>
  </model>
</sdf>
'''


def shader_plugin(fragment, extra_params):
    """Plugin ShaderParam: vertex shader bersama + fragment shader tertentu."""
    def param(name, value=None, typ=None, shader='fragment'):
        out = f'<param><shader>{shader}</shader><name>{name}</name>'
        if typ:
            out += f'<type>{typ}</type>'
        if value is not None:
            out += f'<value>{value}</value>'
        return out + '</param>'

    common = [
        param('worldviewproj_matrix', shader='vertex'),
        param('world_matrix', shader='vertex'),
        param('camera_position'),
        param('t', 'TIME'),
        param('sun_dir', SUN_DIR, 'float_array'),
        param('water_scatter', WATER_SCATTER, 'float_array'),
        param('water_extinction', WATER_EXTINCTION, 'float_array'),
    ]
    params = common + [param(n, v, 'float_array' if isinstance(v, str) else 'float')
                       for n, v in extra_params]
    body = '\n'.join('          ' + p for p in params)
    return f'''
        <plugin filename="gz-sim-shader-param-system" name="gz::sim::systems::ShaderParam">
          <shader language="glsl">
            <vertex>materials/programs/water_vs.glsl</vertex>
            <fragment>materials/programs/{fragment}</fragment>
          </shader>
{body}
        </plugin>'''


def build_water_fx():
    surface_params = [('sky_zenith', SKY_ZENITH), ('sky_horizon', SKY_HORIZON),
                      ('ripple', RIPPLE)]
    pool_params = [
        ('sun_color', SUN_COLOR), ('ambient', AMBIENT),
        ('caustic_strength', CAUSTIC_STRENGTH), ('caustic_scale', CAUSTIC_SCALE),
        ('tile_color', TILE_RGB), ('grout_color', GROUT_RGB),
        ('tile_size', TILE_SIZE), ('grout_width', GROUT_W),
        ('lane_color', LANE_RGB), ('lane_y0', LANE_YS[0]),
        ('lane_dy', LANE_YS[1] - LANE_YS[0]), ('lane_n', float(len(LANE_YS))),
        ('lane_w', LANE_W), ('lane_x0', LANE_END_GAP), ('lane_x1', LENGTH - LANE_END_GAP),
        ('lane_t_len', LANE_T_LEN),
    ]
    pool_shader = shader_plugin('pool_fs.glsl', pool_params)

    def overlay(name, pose, size):
        p = ' '.join(f(v) for v in pose)
        s = ' '.join(f(v) for v in size)
        return (f'      <visual name="{name}"><pose>{p}</pose>'
                f'<geometry><box><size>{s}</size></box></geometry>{pool_shader}\n      </visual>')

    parts = []
    parts.append('      <!-- Permukaan air: dua bidang (hadap atas / bawah), shader surface_fs -->')
    for name, nz in (('surface_top', 1), ('surface_bottom', -1)):
        parts.append(surface_plane(name, nz, '<transparency>0.5</transparency>'
                                   + material(WATER_RGB)
                                   + shader_plugin('surface_fs.glsl',
                                                   surface_params + [('side', float(nz))]))
                     + '\n      </visual>')

    # Lapisan tipis di atas lantai dan dinding asli (visual saja), shader pool_fs.
    # Box, bukan plane: tidak bergantung pada arah sisi bidang.
    lift = FX_LIFT
    parts.append('      <!-- Lapisan lantai: ubin, lane, kaustik, kabut air (shader pool_fs) -->')
    parts.append(overlay('fx_floor_shallow',
                         (SHALLOW_LEN / 2, 0, -SHALLOW_DEPTH + lift, 0, 0, 0),
                         (SHALLOW_LEN, WIDTH, FX_T)))
    top_cx = (X_SLOPE_START + X_SLOPE_END) / 2
    top_cz = -(SHALLOW_DEPTH + DEEP_DEPTH) / 2
    parts.append(overlay('fx_floor_slope',
                         (top_cx + lift * math.sin(PITCH), 0,
                          top_cz + lift * math.cos(PITCH), 0, PITCH, 0),
                         (SLOPE_TRUE_LEN, WIDTH, FX_T)))
    parts.append(overlay('fx_floor_deep',
                         (X_SLOPE_END + DEEP_LEN / 2, 0, -DEEP_DEPTH + lift, 0, 0, 0),
                         (DEEP_LEN, WIDTH, FX_T)))

    parts.append('      <!-- Lapisan dinding (sisi dalam kolam) -->')
    bottom = -DEEP_DEPTH
    h = COPING - bottom
    zc = (COPING + bottom) / 2
    parts.append(overlay('fx_wall_shallow', (lift, 0, zc, 0, 0, 0), (FX_T, WIDTH, h)))
    parts.append(overlay('fx_wall_deep', (LENGTH - lift, 0, zc, 0, 0, 0), (FX_T, WIDTH, h)))
    parts.append(overlay('fx_wall_left', (LENGTH / 2, WIDTH / 2 - lift, zc, 0, 0, 0),
                         (LENGTH, FX_T, h)))
    parts.append(overlay('fx_wall_right', (LENGTH / 2, -WIDTH / 2 + lift, zc, 0, 0, 0),
                         (LENGTH, FX_T, h)))

    body = '\n'.join(parts)
    return f'''<?xml version="1.0"?>
<!--
  DIBUAT OTOMATIS oleh tools/generate_pool.py. Jangan edit langsung; ubah konstanta
  "Efek air" di skrip lalu jalankan ulang. Shader: materials/programs/*.glsl.

  Air kolam realistis (efek air NYALA), pengganti model sauvc_water:
    - surface_top / surface_bottom: riak bergerak, Fresnel, pantulan langit, kilau matahari,
      Snell's window dan kabut air saat dilihat dari bawah.
    - fx_floor_* / fx_wall_*: lapisan {f(FX_T * 1000)} mm, {f(FX_LIFT * 1000)} mm di atas lantai/dinding asli.
      Ubin {f(TILE_SIZE * 100)} cm, garis lane, kaustik, cahaya teredam kedalaman, kabut air.
  Visual saja, tanpa collision dan tanpa pengaruh ke fisika. Hanya pas untuk sauvc_pool.
  Shader tidak memakai lampu Gazebo dan tidak menerima bayangan; objek lain (AUV, gate)
  tetap memakai material biasa, jadi tidak kena kabut air.
-->
<sdf version="1.9">
  <model name="sauvc_water_fx">
    <static>true</static>
    <link name="link">
{body}
    </link>
  </model>
</sdf>
'''


def write_model(name, sdf, description):
    here = os.path.dirname(os.path.abspath(__file__))
    out_dir = os.path.join(here, '..', 'models', name)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'model.sdf'), 'w') as fh:
        fh.write(sdf)
    with open(os.path.join(out_dir, 'model.config'), 'w') as fh:
        fh.write(f'''<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>0.1</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>{description}</description>
</model>
''')
    print('ditulis:', os.path.normpath(out_dir))


def main():
    write_model('sauvc_pool', build(),
                'Kolam olimpiade 50 x 25 m arena SAUVC 2027, lantai 1.28 m -> 2 m. '
                'Dibuat oleh tools/generate_pool.py.')
    write_model('sauvc_water', build_water(),
                'Permukaan air polos kolam SAUVC (efek air mati). Dibuat oleh tools/generate_pool.py.')
    write_model('sauvc_water_fx', build_water_fx(),
                'Air kolam realistis SAUVC: riak, kaustik, ubin, kabut air (shader GLSL). '
                'Dibuat oleh tools/generate_pool.py.')


if __name__ == '__main__':
    main()
