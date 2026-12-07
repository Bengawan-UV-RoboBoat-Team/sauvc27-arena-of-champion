#!/usr/bin/env python3
r"""Membuat model drum merah dan biru (rulebook 9.2 "Target Acquisition", drums-2017.jpg):
    models/sauvc_drum_red/
    models/sauvc_drum_blue/

Ubah ukuran / warna di bagian KONSTANTA, lalu jalankan:
    python3 src/sauvc_sim/tools/generate_drums.py

Bentuk (rulebook: diameter 60 cm, kedalaman 30 cm):
    - Ember silinder berongga dengan bagian atas terbuka (bisa dimasuki bola).
    - Origin di tengah bawah dasar ember, tepat di permukaan mat (z = 0).
    - Statis; visual pakai cylinder + ring box 32 segmen, collision pakai ring box 16 segmen.
"""

import math
import os

# ---------------- KONSTANTA ----------------
DIAMETER = 0.60        # diameter luar (m)
DEPTH = 0.30           # tinggi / kedalaman drum (m)
WALL_T = 0.015         # tebal dinding dan alas (m)
RIM_T = 0.024          # tebal bibir atas (m)
RIM_H = 0.016          # tinggi bibir atas (m)

N_VIS = 32             # jumlah segmen visual dinding melingkar
N_COL = 16             # jumlah segmen collision dinding melingkar

COLORS = {
    # nama: (diffuse RGB, emissive RGB). Emissive kecil supaya warna tetap terbaca di air yang teduh.
    'red':  ('0.80 0.06 0.05', '0.16 0.01 0.01'),
    'blue': ('0.12 0.42 0.88', '0.03 0.09 0.20'),
}

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, '..', 'models')


def f(v):
    return f'{v:.6f}'.rstrip('0').rstrip('.') if abs(v) > 1e-12 else '0'


def model_config(color):
    label = 'merah' if color == 'red' else 'biru'
    return f'''<?xml version="1.0"?>
<model>
  <name>sauvc_drum_{color}</name>
  <version>0.1</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>
    Drum target {label} SAUVC 2027 (rulebook 9.2): diameter 60 cm, kedalaman 30 cm,
    berongga dan terbuka di atas, diletakkan di atas mat hijau target zone.
  </description>
</model>
'''


def model_sdf(color):
    diffuse, emissive = COLORS[color]
    r_out = DIAMETER / 2
    r_mid = r_out - WALL_T / 2
    wall_h = DEPTH - WALL_T
    wall_zc = WALL_T + wall_h / 2
    rim_r = r_out - WALL_T / 2 + 0.002
    rim_zc = DEPTH - RIM_H / 2 + 0.0002

    mat = (f'<material><ambient>{diffuse} 1</ambient><diffuse>{diffuse} 1</diffuse>'
           f'<emissive>{emissive} 1</emissive><specular>0.2 0.2 0.2 1</specular></material>')

    # Collision: alas persegi di dalam lingkaran + 16 segmen dinding berongga
    cols = []
    base_w = f(r_out * math.sqrt(2) * 0.98)
    cols.append(f'      <collision name="bottom_c"><pose>0 0 {f(WALL_T / 2)} 0 0 0</pose>'
                f'<geometry><box><size>{base_w} {base_w} {f(WALL_T)}</size></box></geometry></collision>')
    col_w = 2 * r_out * math.tan(math.pi / N_COL) + 0.002
    for i in range(N_COL):
        a = i * 2 * math.pi / N_COL
        x, y = r_mid * math.cos(a), r_mid * math.sin(a)
        cols.append(f'      <collision name="wall_{i}_c"><pose>{f(x)} {f(y)} {f(wall_zc)} 0 0 {f(a)}</pose>'
                    f'<geometry><box><size>{f(WALL_T)} {f(col_w)} {f(wall_h)}</size></box></geometry></collision>')

    # Visual: alas silinder + 32 segmen dinding + 32 segmen bibir atas
    # Segmen ganjil digeser 0.2 mm untuk menghindari z-fighting pada bidang yang berhimpit.
    vis = [
        f'      <visual name="bottom_v"><pose>0 0 {f(WALL_T / 2)} 0 0 0</pose>'
        f'<geometry><cylinder><radius>{f(r_out)}</radius><length>{f(WALL_T)}</length></cylinder></geometry>'
        f'{mat}</visual>'
    ]
    vis_w = 2 * r_out * math.tan(math.pi / N_VIS) + 0.001
    rim_w = 2 * (rim_r + RIM_T / 2) * math.tan(math.pi / N_VIS) + 0.001
    for i in range(N_VIS):
        a = i * 2 * math.pi / N_VIS
        dz = -0.0002 if i % 2 else 0.0
        dr = 0.0002 if i % 2 else 0.0
        wx, wy = (r_mid + dr) * math.cos(a), (r_mid + dr) * math.sin(a)
        vis.append(
            f'      <visual name="wall_{i}_v"><pose>{f(wx)} {f(wy)} {f(wall_zc)} 0 0 {f(a)}</pose>'
            f'<geometry><box><size>{f(WALL_T)} {f(vis_w)} {f(wall_h + dz)}</size></box></geometry>'
            f'{mat}</visual>'
        )
        rx, ry = (rim_r + dr) * math.cos(a), (rim_r + dr) * math.sin(a)
        vis.append(
            f'      <visual name="rim_{i}_v"><pose>{f(rx)} {f(ry)} {f(rim_zc)} 0 0 {f(a)}</pose>'
            f'<geometry><box><size>{f(RIM_T)} {f(rim_w)} {f(RIM_H + dz)}</size></box></geometry>'
            f'{mat}</visual>'
        )

    return f'''<?xml version="1.0"?>
<!--
  DIBUAT OTOMATIS oleh tools/generate_drums.py. Jangan edit langsung; ubah konstanta
  di skrip lalu jalankan ulang.

  Drum {color} SAUVC 2027 (rulebook 9.2): diameter {int(DIAMETER * 100)} cm, kedalaman {int(DEPTH * 100)} cm.
  Origin di tengah bawah alas, tepat di permukaan mat target zone (z = 0).
-->
<sdf version="1.9">
  <model name="sauvc_drum_{color}">
    <static>true</static>
    <link name="link">
      <!-- ===== Collision ===== -->
{chr(10).join(cols)}

      <!-- ===== Visual ===== -->
{chr(10).join(vis)}
    </link>
  </model>
</sdf>
'''


def main():
    for color in COLORS:
        out = os.path.join(MODELS, f'sauvc_drum_{color}')
        os.makedirs(out, exist_ok=True)
        with open(os.path.join(out, 'model.config'), 'w') as fh:
            fh.write(model_config(color))
        with open(os.path.join(out, 'model.sdf'), 'w') as fh:
            fh.write(model_sdf(color))
        print(f'Tulis {os.path.relpath(out)}/')


if __name__ == '__main__':
    main()
