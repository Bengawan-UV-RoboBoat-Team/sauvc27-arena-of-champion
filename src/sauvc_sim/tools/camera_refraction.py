#!/usr/bin/env python3
r"""Parameter kamera Gazebo untuk webcam di balik jendela datar (flat port) di dalam air.

    python3 src/sauvc_sim/tools/camera_refraction.py

Cetak <horizontal_fov> dan <distortion> k1, k2 untuk sensor kamera di models/sauvc_auv/model.sdf.
Salin hasilnya ke sana kalau konstanta di bawah diubah.

Fisika (jendela datar tipis, kamera menempel di jendela):
    Sinar dari air dengan sudut theta_w ke sumbu optik dibiaskan di jendela (Snell):
        sin(theta_a) = n * sin(theta_w),   n = n_air_kolam / n_udara = 1.333
    lalu lensa (pinhole, di udara) memetakan theta_a ke bidang gambar:
        r = f_a * tan(theta_a)
    Akibatnya di dalam air:
      1. FOV menyempit: sudut tepi gambar theta_w = asin(sin(theta_a_tepi) / n).
      2. Bagian tengah diperbesar ~n kali (focal efektif f_w = n * f_a).
      3. Distorsi pincushion: makin ke tepi, objek makin "tertarik" keluar.
    Tebal kaca/akrilik tidak mengubah sudut (permukaan sejajar), jadi diabaikan.

Di Gazebo: kamera pinhole dengan focal f_w (dari horizontal_fov) + distorsi Brown
    r_d = r_u * (1 + k1 r_u^2 + k2 r_u^4)      (r dinormalisasi dengan f_w)
k1, k2 dicocokkan (least squares) ke pemetaan Snell sampai sudut pojok gambar.
"""

import math

import numpy as np

# ---------------- KONSTANTA ----------------
HFOV_AIR_DEG = 70.42   # Logitech C920 / C922: diagonal 78 derajat, horizontal 70.42 (spesifikasi, di udara)
WIDTH, HEIGHT = 640, 480   # sama dengan cameras.yaml di sauvc-27-win
N_WATER = 1.333        # indeks bias air kolam (air tawar ~1.333, air laut ~1.34)


def main():
    tan_h = math.tan(math.radians(HFOV_AIR_DEG) / 2)
    tan_v = tan_h * HEIGHT / WIDTH
    tan_corner = math.hypot(tan_h, tan_v)

    # Sudut di air untuk tepi gambar (Snell)
    def water_angle(tan_air):
        return math.degrees(math.asin(math.sin(math.atan(tan_air)) / N_WATER))

    hfov_w = 2 * water_angle(tan_h)
    vfov_w = 2 * water_angle(tan_v)
    dfov_w = 2 * water_angle(tan_corner)

    # Pinhole dengan focal efektif f_w = n * f_a
    hfov_pin = 2 * math.degrees(math.atan(tan_h / N_WATER))

    # Pemetaan sebenarnya, dinormalisasi dengan f_w:
    #   r_u = tan(theta_w) (pinhole ideal di air), r_d = tan(theta_a) / n
    theta_corner = math.radians(dfov_w / 2)
    th = np.linspace(1e-4, theta_corner, 400)
    r_u = np.tan(th)
    r_d = np.tan(np.arcsin(N_WATER * np.sin(th))) / N_WATER
    ratio = r_d / r_u - 1
    A = np.stack([r_u ** 2, r_u ** 4], axis=1)
    (k1, k2), *_ = np.linalg.lstsq(A, ratio, rcond=None)
    fit = r_u * (1 + k1 * r_u ** 2 + k2 * r_u ** 4)
    err_px = np.max(np.abs(fit - r_d)) * (WIDTH / 2) / (tan_h / N_WATER)

    print(f'Kamera {WIDTH}x{HEIGHT}, HFOV udara {HFOV_AIR_DEG} deg, n = {N_WATER}')
    print(f'FOV di air (Snell):  H {hfov_w:.2f}  V {vfov_w:.2f}  diagonal {dfov_w:.2f} deg')
    print(f'FOV di udara:        H {HFOV_AIR_DEG:.2f}  V {2 * math.degrees(math.atan(tan_v)):.2f} deg')
    print()
    print('Untuk SDF:')
    print(f'  <horizontal_fov>{math.radians(hfov_pin):.5f}</horizontal_fov>   '
          f'<!-- {hfov_pin:.2f} deg, pinhole focal f_w = n f_a -->')
    print(f'  <distortion><k1>{k1:.5f}</k1><k2>{k2:.5f}</k2>...')
    print(f'  (galat cocokan maks {err_px:.2f} px)')
    f_air = (WIDTH / 2) / tan_h
    print()
    print('Cek: posisi piksel horizontal objek di sudut air theta_w (dari tengah gambar):')
    for deg in (5, 10, 15, 20, 25):
        ta = math.asin(N_WATER * math.sin(math.radians(deg)))
        print(f'  {deg:2d} deg -> {f_air * math.tan(ta):6.1f} px')


if __name__ == '__main__':
    main()
