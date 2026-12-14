# odom_eval: uji odometri localization_node di Gazebo

Menguji `localization_node` (repo AUV, package `localization`: optical flow kamera bawah + IMU + kedalaman)
terhadap posisi sebenarnya dari Gazebo (`/sim/ground_truth/odom`).

## Pakai

```bash
cd src/sauvc_sim/tools/odom_eval
./run_video.sh /tmp/odom_run1                 # ~3.5 menit: arena + SITL + misi video, direkam ke bag (~1.5 GB)
python3 compare.py /tmp/odom_run1/bag         # odometri vs ground truth
python3 replay.py /tmp/odom_run1/bag          # flow per frame vs ground truth, offline
python3 replay.py /tmp/odom_run1/bag --gt-z --gt-att   # pakai z / attitude ground truth: cari sumber error
```

- `run_video.sh`: menjalankan arena headless, ArduSub SITL (tanpa MAVProxy), `localization_node`
  (`initial_xy` = spawn start_zone (36, -11.79), `surface_z` -0.063), bringup `sim.launch.py mission_mode:=video`,
  dan `ros2 bag record`. Berhenti 15 s setelah `Video/Hold`, lalu mematikan semua yang dijalankannya
  (ROS_DOMAIN_ID 88, GZ_PARTITION sendiri). Argumen tambahan diteruskan ke `localization_node`, mis.
  `-p flow_rate:=15.0`.
- Misi video: dive 0.8 m, maju ~16 m ke +y (sampai ~1.7 m/s di sim), putar 180°, kembali, tahan.
- Butuh `ros2 bag` (mcap), Python `rosbag2_py`. Repo AUV dicari di `$SAUVC_WIN` (default ~/sauvc-27-win).

## Catatan dari uji 2026-12-13

- Lantai sim bertekstur hanya dengan `water_fx` (ubin 25 cm + nat dari shader). `water_fx:=false` = lantai polos,
  optical flow hanya dari garis lane.
- MAVROS memberi stamp waktu dinding, kamera Gazebo waktu sim: `localization_node` otomatis memakai waktu tiba.
- Skala flow (replay): dengan z dari `rel_alt` dan nol di permukaan saat arm, 1.035. Penyebabnya: saat mengapung
  base_link sudah 6.3 cm di bawah air (`surface_z`). Dengan z ground truth, 1.010.
- 15 fps: sebagian frame gagal di atas ~1.2 m/s (perpindahan ~ setengah ubin per frame). 30 fps: tidak ada yang gagal.
- `filter_replay.py <bag> [--sigma-acc] [--tau] [--gate] [--max-reject]`: replay filter x, y dari `/localization/flow`
  di bag dengan parameter lain, tanpa sim. `sigma_acc` 0.3: error maks 1.71 m (flow saat mengerem ditolak
  gerbang); 2.0: 0.59 m.
- Hasil akhir (`sigma_acc` 2.0, 30 fps, `surface_z` -0.063): error maks 0.73 m, akhir 0.72 m dari 37 m (1.9%).

## Pantau langsung (teleop / misi)

`python3 live_compare.py`: tiap 1 s mencetak `/localization/odom` di samping `/sim/ground_truth/odom`, error, sigma,
kecepatan, dan `/flares/map`. Jalankan `localization_node` dengan `initial_xy` = posisi spawn supaya sebanding.
