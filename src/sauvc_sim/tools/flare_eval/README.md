# flare_eval: uji presisi detektor flare di Gazebo

Mengukur presisi dan recall `FlareDetector` (repo AUV, `vision/hsv.py`) pada gambar kamera depan sim,
dibandingkan dengan posisi flare yang sebenarnya (ground truth Gazebo).

| File | Isi |
| --- | --- |
| `capture.py` | Teleport AUV ke pose acak di sekitar flare dan pengecoh, simpan gambar + pose ground truth + `objects.json` (pose prop dari Gazebo) |
| `scene.py` | Geometri prop (flare, tiang gate, orange flare, drum, gate kualifikasi) dan proyeksi ke piksel kamera sim, termasuk pembiasan Snell seperti `nodes/underwater_camera.py` |
| `evaluate.py` | Jalankan detektor di dataset, hitung TP / FP / presisi / recall per jarak |
| `detector.py` | `FlareDetector` dengan parameter dari `bringup/config/params.yaml` repo AUV (`$SAUVC_WIN`, default `~/sauvc-27-win`) |

## Cara pakai

```bash
# Terminal 1: arena tanpa GUI, posisi prop tetap (taruh flare dekat pengecoh supaya ujiannya berat)
export ROS_DOMAIN_ID=88 GZ_PARTITION=flaretest      # terpisah dari sesi lain
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf gui:=false recorder:=false \
    nav_gate:=33 flare_yellow:=33.4,0.9 flare_red:=24.9,8.3 orange_flare:=44,-7 flare_blue:=43,-5.6 drums:=1

# Terminal 2 (env sama): rekam ~575 gambar (~12 menit), lalu evaluasi
cd src/sauvc_sim/tools/flare_eval
python3 capture.py ~/flare_ds_c 777
python3 evaluate.py ~/flare_ds_c --dump ~/flare_ds_c_fp      # gambar false positive ke folder ini
```

- **TP**: box `flare_X` yang tengahnya di tiang `flare_X` (toleransi ±6 px atau setengah lebar + 4 px) dan tumpang tinggi >= 30%.
- **FP**: box flare lain, termasuk warna salah. Kolom "FP dari" menyebut objek di lokasi itu (`kosong` = tidak ada objek yang dikenal).
- **Recall** hanya dihitung untuk flare yang tingginya >= 15 px dan tengahnya di dalam gambar. Flare yang tertutup objek lain tetap dihitung, jadi recall sedikit pesimis.
- Detektor lain bisa diuji dengan `python3 evaluate.py <dataset> modul:fungsi`, asal fungsinya mengembalikan objek dengan `detect(rgb) -> list[Box]`.

Jangan menyetel threshold dengan dataset yang sama yang dipakai untuk melaporkan hasil. Rekam susunan baru untuk angka akhir.

## Hasil 2026-12-12

Tiga susunan arena, masing-masing 575 gambar:
- A: dipakai untuk menyetel.
- B: flare di samping pengecohnya; dipakai untuk menemukan bug.
- C: susunan baru, tidak dipakai menyetel sama sekali.

| Dataset | Presisi total | Merah / kuning / biru |
| --- | --- | --- |
| A | 0.993 | 0.993 / 0.992 / 0.994 |
| B | 0.992 | 0.984 / 1.000 / 0.993 |
| C (uji) | 0.978 | 0.945 / 0.992 / 0.993 |

Baseline HSV polos (rentang warna + syarat tegak, tanpa uji bentuk) di dataset yang sama: 0.41..0.43.
Rincian dan kelemahan yang tersisa: `sauvc_ws/src/vision/README.md` repo AUV.

## Uji posisi flare (flare_mapper)

`sweep_map.py` menguji `flare_mapper` (repo AUV, package `localization`) memakai odometri ground truth sim:

```bash
# T1: sim dengan flare di posisi tetap
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf gui:=false recorder:=false \
  flare_red:=30,4 flare_yellow:=34,7 flare_blue:=38,2
# T2 dan T3 (repo AUV, source install/setup.bash, P=install/bringup/share/bringup/config/params.yaml)
ros2 run vision vision_node --ros-args --params-file $P -p detector:=hsv -p cameras:="[front]" \
  -p show:="'false'" -p record:="'false'" -p use_sim_time:=true
ros2 run localization flare_mapper --ros-args --params-file $P \
  -p odom_topic:=/sim/ground_truth/odom -p use_sim_time:=true
# T4
python3 sweep_map.py
```

Hasil 2026-12-12, satu sapuan: merah (30.09, 4.03) error 9 cm, kuning (33.96, 7.03) 5 cm, biru (38.01, 2.02)
2 cm. Replay offline dataset A/B/C (deteksi + pose GT, yaw diberi noise 1°): satu pengukuran median 11-13 cm,
posisi di peta 1-6 cm.
