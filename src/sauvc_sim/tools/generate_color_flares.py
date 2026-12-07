#!/usr/bin/env python3
r"""Membuat model flare merah, kuning, biru (rulebook 9.x "Flares", Figure flares-2024):
    models/sauvc_flare_red/
    models/sauvc_flare_yellow/
    models/sauvc_flare_blue/

Ketiganya sama kecuali warna. Ubah ukuran / massa di bagian KONSTANTA, lalu jalankan:
    python3 src/sauvc_sim/tools/generate_color_flares.py

Bentuk (rulebook: tinggi 80 cm, diameter ~1.6 cm, bola golf standar di atasnya):

        ( )        bola golf, link terpisah, duduk di dudukan 4 bibir kecil
        _|_        dudukan: bola jatuh kalau tiang miring > SEAT_ANGLE atau tiang tersentak
         |
         |         tiang 1.6 cm, total 80 cm dari lantai
         |
      [_____]      pelat dasar berat, tidak dibaut: tiang bisa terdorong / terguling

Fisika:
    - Tidak statis. Didorong AUV -> tiang bergeser atau terguling, bola golf jatuh.
    - Collision box & sphere saja: graded_buoyancy di world tidak menghitung cylinder.
    - Bola golf di air hampir melayang (45.9 g, daya apung ~41.7 g), jadi sentakan kecil
      sudah cukup menjatuhkannya.
    - Hambatan air lewat plugin Hydrodynamics per link (POLE_DRAG_*, BALL_DRAG).
    - <self_collide> wajib: tanpa itu bola (link lain di model yang sama) menembus dudukan.
"""

import math
import os

# ---------------- KONSTANTA ----------------
HEIGHT = 0.80          # tinggi total dari lantai sampai puncak tiang (m)
ROD_D = 0.016          # diameter tiang (m)
ROD_MASS = 0.15        # kg

BASE_W = 0.15          # pelat dasar persegi (m)
BASE_T = 0.025
BASE_MASS = 2.0        # kg. Berat bersih di air ~1.4 kg: geser butuh ~7 N, guling ~1.3 N di puncak
BASE_MU = 0.5          # gesekan pelat dengan lantai

BALL_R = 0.02135       # bola golf standar, diameter 42.7 mm
BALL_MASS = 0.04593    # kg (maks rules of golf)

# Hambatan air (gz Hydrodynamics, frame link). Tanpa ini tiang dan bola meluncur / menggelinding
# terus setelah didorong (tidak ada hambatan lain di world). Perkiraan 0.5 * rho * Cd * A.
POLE_DRAG_SIDE = -9.5  # kg/m: batang 1.6 x 77.5 cm (Cd 1.2) + sisi pelat (Cd 1.1)
POLE_DRAG_UP = -13.5   # kg/m: muka pelat dasar
POLE_DRAG_TILT = -1.0  # kg m^2: guling/angguk, integral hambatan sepanjang batang
BALL_DRAG = -0.336     # kg/m: bola 4.27 cm, Cd 0.47

SEAT_ANGLE = 20.0      # derajat: bola menggelinding jatuh kalau tiang miring lebih dari ini
LIP_H = 0.003          # tinggi bibir dudukan di atas puncak tiang
LIP_T = 0.002          # tebal bibir (radial)
LIP_L = 0.006          # panjang bibir (tangensial)

COLORS = {
    # nama: (diffuse RGB, emissive RGB). Emissive kecil supaya warna tetap terbaca di air yang teduh.
    'red':    ('0.80 0.05 0.04', '0.20 0.01 0.01'),
    'yellow': ('0.95 0.75 0.10', '0.24 0.19 0.02'),
    'blue':   ('0.15 0.40 0.85', '0.03 0.09 0.20'),
}

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, '..', 'models')


def f(v):
    return f'{v:.6f}'.rstrip('0').rstrip('.') if abs(v) > 1e-12 else '0'


def box_inertia(m, sx, sy, sz):
    return (m * (sy * sy + sz * sz) / 12, m * (sx * sx + sz * sz) / 12,
            m * (sx * sx + sy * sy) / 12)


def pole_inertial():
    """Massa, pusat massa, dan inersia link tiang (pelat + batang), di pusat massa."""
    rod_len = HEIGHT - BASE_T
    parts = [  # (massa, z pusat, inersia sendiri)
        (BASE_MASS, BASE_T / 2, box_inertia(BASE_MASS, BASE_W, BASE_W, BASE_T)),
        (ROD_MASS, BASE_T + rod_len / 2, box_inertia(ROD_MASS, ROD_D, ROD_D, rod_len)),
    ]
    m = sum(p[0] for p in parts)
    zc = sum(p[0] * p[1] for p in parts) / m
    ixx = sum(p[2][0] + p[0] * (p[1] - zc) ** 2 for p in parts)
    izz = sum(p[2][2] for p in parts)
    return m, zc, ixx, izz


def seat_geometry():
    """Jari-jari dalam bibir dan tinggi pusat bola di atas lantai.
    Bola menyentuh tepi dalam bibir; garis sentuh membentuk SEAT_ANGLE dengan vertikal."""
    a = math.radians(SEAT_ANGLE)
    r_in = BALL_R * math.sin(a)
    if r_in > ROD_D / 2:
        raise SystemExit('SEAT_ANGLE terlalu besar: bibir keluar dari tiang')
    ball_z = HEIGHT + LIP_H + BALL_R * math.cos(a)
    return r_in, ball_z


def model_sdf(color):
    diffuse, emissive = COLORS[color]
    rod_len = HEIGHT - BASE_T
    m, zc, ixx, izz = pole_inertial()
    r_in, ball_z = seat_geometry()
    lip_r = r_in + LIP_T / 2
    lip_z = HEIGHT + LIP_H / 2
    i_ball = 2 / 5 * BALL_MASS * BALL_R ** 2

    mat = (f'<material><ambient>{diffuse} 1</ambient><diffuse>{diffuse} 1</diffuse>'
           f'<emissive>{emissive} 1</emissive><specular>0.3 0.3 0.3 1</specular></material>')

    lips_c, lips_v = [], []
    for i in range(4):
        yaw = i * math.pi / 2
        x, y = lip_r * math.cos(yaw), lip_r * math.sin(yaw)
        pose = f'{f(x)} {f(y)} {f(lip_z)} 0 0 {f(yaw)}'
        size = f'{f(LIP_T)} {f(LIP_L)} {f(LIP_H)}'
        lips_c.append(f'''      <collision name="lip_{i}_c">
        <pose>{pose}</pose>
        <geometry><box><size>{size}</size></box></geometry>
      </collision>''')
        lips_v.append(f'''      <visual name="lip_{i}_v">
        <pose>{pose}</pose>
        <geometry><box><size>{size}</size></box></geometry>
        {mat}
      </visual>''')

    return f'''<?xml version="1.0"?>
<!--
  DIBUAT OTOMATIS oleh tools/generate_color_flares.py. Jangan edit langsung; ubah konstanta
  di skrip lalu jalankan ulang.

  Flare {color} SAUVC 2027: tinggi {f(HEIGHT * 100)} cm, diameter {f(ROD_D * 100)} cm, bola golf di atasnya.
  Origin model = tengah bawah pelat dasar, tepat di lantai kolam. Di world, pose z = tinggi lantai
  (launch/sim.launch.py, floor_z()).
  Dinamis: didorong AUV -> tiang bergeser / terguling, bola golf jatuh dari dudukan
  (jatuh kalau tiang miring > {f(SEAT_ANGLE)} derajat atau tersentak).
-->
<sdf version="1.9">
  <model name="sauvc_flare_{color}">
    <!-- Wajib: bola dan tiang adalah dua link di model ini; tanpa self_collide bola menembus dudukan. -->
    <self_collide>true</self_collide>

    <link name="pole">
      <inertial>
        <pose>0 0 {f(zc)} 0 0 0</pose>
        <mass>{f(m)}</mass>
        <inertia>
          <ixx>{f(ixx)}</ixx><iyy>{f(ixx)}</iyy><izz>{f(izz)}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>

      <!-- ===== Collision (box; volumenya menentukan daya apung) ===== -->
      <collision name="base_c">
        <pose>0 0 {f(BASE_T / 2)} 0 0 0</pose>
        <geometry><box><size>{f(BASE_W)} {f(BASE_W)} {f(BASE_T)}</size></box></geometry>
        <surface><friction><ode><mu>{f(BASE_MU)}</mu><mu2>{f(BASE_MU)}</mu2></ode></friction></surface>
      </collision>
      <collision name="rod_c">
        <pose>0 0 {f(BASE_T + rod_len / 2)} 0 0 0</pose>
        <geometry><box><size>{f(ROD_D)} {f(ROD_D)} {f(rod_len)}</size></box></geometry>
      </collision>
{chr(10).join(lips_c)}

      <!-- ===== Visual ===== -->
      <visual name="base_v">
        <pose>0 0 {f(BASE_T / 2)} 0 0 0</pose>
        <geometry><box><size>{f(BASE_W)} {f(BASE_W)} {f(BASE_T)}</size></box></geometry>
        {mat}
      </visual>
      <visual name="rod_v">
        <pose>0 0 {f(BASE_T + rod_len / 2)} 0 0 0</pose>
        <geometry><cylinder><radius>{f(ROD_D / 2)}</radius><length>{f(rod_len)}</length></cylinder></geometry>
        {mat}
      </visual>
{chr(10).join(lips_v)}
    </link>

    <link name="golf_ball">
      <pose>0 0 {f(ball_z)} 0 0 0</pose>
      <inertial>
        <mass>{f(BALL_MASS)}</mass>
        <inertia>
          <ixx>{i_ball:.3e}</ixx><iyy>{i_ball:.3e}</iyy><izz>{i_ball:.3e}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="ball_c">
        <geometry><sphere><radius>{f(BALL_R)}</radius></sphere></geometry>
      </collision>
      <visual name="ball_v">
        <geometry><sphere><radius>{f(BALL_R)}</radius></sphere></geometry>
        <material>
          <ambient>0.95 0.95 0.93 1</ambient><diffuse>0.95 0.95 0.93 1</diffuse>
          <emissive>0.25 0.25 0.25 1</emissive><specular>0.5 0.5 0.5 1</specular>
        </material>
      </visual>
    </link>

    <!-- Hambatan air. Perkiraan 0.5 * rho * Cd * A, lihat tools/generate_color_flares.py. -->
    <plugin filename="gz-sim-hydrodynamics-system" name="gz::sim::systems::Hydrodynamics">
      <link_name>pole</link_name>
      <water_density>1000</water_density>
      <xU>-0.5</xU>  <xUabsU>{f(POLE_DRAG_SIDE)}</xUabsU>
      <yV>-0.5</yV>  <yVabsV>{f(POLE_DRAG_SIDE)}</yVabsV>
      <zW>-0.5</zW>  <zWabsW>{f(POLE_DRAG_UP)}</zWabsW>
      <kP>-0.05</kP> <kPabsP>{f(POLE_DRAG_TILT)}</kPabsP>
      <mQ>-0.05</mQ> <mQabsQ>{f(POLE_DRAG_TILT)}</mQabsQ>
      <nR>-0.001</nR> <nRabsR>-0.001</nRabsR>
    </plugin>
    <plugin filename="gz-sim-hydrodynamics-system" name="gz::sim::systems::Hydrodynamics">
      <link_name>golf_ball</link_name>
      <water_density>1000</water_density>
      <xU>-0.01</xU> <xUabsU>{f(BALL_DRAG)}</xUabsU>
      <yV>-0.01</yV> <yVabsV>{f(BALL_DRAG)}</yVabsV>
      <zW>-0.01</zW> <zWabsW>{f(BALL_DRAG)}</zWabsW>
      <kP>-1e-5</kP> <kPabsP>-1e-6</kPabsP>
      <mQ>-1e-5</mQ> <mQabsQ>-1e-6</mQabsQ>
      <nR>-1e-5</nR> <nRabsR>-1e-6</nRabsR>
    </plugin>
  </model>
</sdf>
'''


def model_config(color):
    return f'''<?xml version="1.0"?>
<model>
  <name>sauvc_flare_{color}</name>
  <version>0.1</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>
    Flare {color} SAUVC 2027: tiang {f(HEIGHT * 100)} cm, diameter {f(ROD_D * 100)} cm, bola golf di atasnya.
    Dinamis: didorong AUV tiang bergeser / terguling dan bola golf jatuh.
    DIBUAT OTOMATIS oleh tools/generate_color_flares.py. Posisi diacak launch/sim.launch.py.
  </description>
</model>
'''


def main():
    for color in COLORS:
        d = os.path.normpath(os.path.join(MODELS, f'sauvc_flare_{color}'))
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, 'model.sdf'), 'w') as fh:
            fh.write(model_sdf(color))
        with open(os.path.join(d, 'model.config'), 'w') as fh:
            fh.write(model_config(color))
        print(f'ditulis {d}')
    m, zc, _, _ = pole_inertial()
    r_in, ball_z = seat_geometry()
    print(f'tiang {m:.2f} kg (pusat massa z={zc:.3f}), dudukan r={r_in * 1000:.1f} mm, '
          f'pusat bola z={ball_z:.4f}')


if __name__ == '__main__':
    main()
