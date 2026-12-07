# SAUVC 2027 Arena of Champion

Arena virtual SAUVC 2027 di **Gazebo Harmonic**, tersambung ke **ArduSub SITL** dan
workspace [`sauvc-27-win`](../sauvc-27-win) lewat MAVROS.

Status: **kolam arena 50 x 25 m, gate navigasi, orange flare, dan flare merah/kuning/biru sudah ada, props lain belum.** Kamera depan & bawah (dengan pembiasan air) sudah ada; sonar menyusul.

## Environment

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8 (`ros-jazzy-ros-gz`), plugin
[`ardupilot_gazebo`](https://github.com/ArduPilot/ardupilot_gazebo) di `~/ardupilot_gazebo/build`,
ArduSub SITL di `~/ardupilot/build/sitl/bin/ardusub`. Path lain lewat env
`ARDUPILOT_GAZEBO_DIR`, `ARDUPILOT_DIR`, `ARDUPILOT_VENV`.

## Struktur

```
src/sauvc_sim/
  worlds/
    test_tank.sdf      kolam uji 12 x 8 x 2 m (cek rantai Gazebo <-> SITL)
    sauvc_arena.sdf    arena SAUVC 2027: kolam, starting zone, gate qualification, gate navigasi, orange flare,
                       flare R/Y/B; props lain TODO
  models/
    sauvc_pool/        kolam 50 x 25 m (DIBUAT OTOMATIS, jangan edit langsung)
    sauvc_water/       permukaan air polos (DIBUAT OTOMATIS)
    sauvc_water_fx/    air realistis (DIBUAT OTOMATIS, kecuali shader materials/programs/*.glsl)
    sauvc_auv/         AUV "ROV v3": mesh Fusion 360 (meshes/rov_v3.obj + .mtl), 6 thruster
                       frame Vectored + IMU + ArduPilotPlugin + kamera depan & bawah
    sauvc_orange_flare/ orange flare 150 cm, diameter 15 cm, pemberat di lantai (posisi diacak launch)
    sauvc_nav_gate/    gate navigasi 150 x 150 cm, warna 2024, kotak dasar PVC 2022 (posisi diacak launch)
    sauvc_flare_red/   flare merah/kuning/biru 80 cm, diameter 1.6 cm, bola golf di atasnya
    sauvc_flare_yellow/  (DIBUAT OTOMATIS). Dinamis: didorong AUV bergeser / terguling, bola jatuh
    sauvc_flare_blue/    (posisi diacak launch)
                       (prop arena lain: drum, mat, ... nanti di sini juga)
  config/
    bridge.yaml        ros_gz_bridge: /clock, /sim/ground_truth/odom, /sim/thruster/t1..t6,
                       /sim/camera/front|bottom/image_pinhole
    ardusub_gz.parm    parameter tambahan ArduSub SITL
  launch/sim.launch.py
  nodes/underwater_camera.py  pembiasan air (Snell) -> /camera/front|bottom/image_raw
  tools/generate_pool.py   ukuran kolam & tampilan air -> models/sauvc_pool, sauvc_water, sauvc_water_fx
  tools/camera_refraction.py  hitung FOV kamera di air & horizontal_fov sensor Gazebo
  tools/generate_color_flares.py  ukuran, massa, hambatan air flare R/Y/B -> models/sauvc_flare_*
scripts/run_sitl.sh    ArduSub SITL --model JSON (UDP 9002 ke Gazebo)
scripts/water_fx.sh    nyala/matikan efek air saat Gazebo jalan
```

## Build

```bash
cd ~/sauvc27-arena-of-champion
colcon build --symlink-install
source install/setup.bash      # menambah share/sauvc_sim/models ke GZ_SIM_RESOURCE_PATH
```

## Menjalankan

```bash
# Terminal 1: Gazebo
ros2 launch sauvc_sim sim.launch.py                          # test_tank.sdf
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf

# Terminal 2: ArduSub SITL (setelah Gazebo jalan)
scripts/run_sitl.sh            # + MAVProxy (cara A di sauvc-27-win/docs/sitl.md)

# Terminal 3: program AUV dari sauvc-27-win
ros2 launch bringup bringup.launch.py fcu_url:=tcp://127.0.0.1:5762 use_cameras:=false
```

Port sama dengan `sauvc-27-win/docs/sitl.md`: MAVProxy tcp 5760 → udp 14550 (QGC), MAVROS tcp 5762.

Tahapan testing lengkap: [docs/testing-gazebo.md](docs/testing-gazebo.md).

### Posisi prop acak (orange flare, gate navigasi, flare R/Y/B)

Di world arena, setiap launch menaruh prop ini di posisi acak dalam zona rulebook (Figure 5).
z otomatis = tinggi lantai di posisi x.

| Prop | Zona | Argumen |
| --- | --- | --- |
| Orange flare | 4–8 m dari dinding sisi starting zone (y = −8.5 … −4.5), x = 10.5 … 49.5 (batas qualification arena sampai dinding kanan, margin 0.5 m) | `orange_flare`, `orange_flare_seed` |
| Gate navigasi | Garis ~12 m dari dinding sisi starting zone (y = −0.5), sepanjang main arena 28 m dari dinding kanan: x = 23 … 49 (margin 1 m). AUV lewat searah +y, tiang merah di −x | `nav_gate`, `nav_gate_seed` |
| Flare merah / kuning / biru | Di mana saja di main arena: x = 22.5 … 49.5, y = −12 … 12 (margin 0.5 m dari dinding dan batas main arena x = 22) | `flare_red`, `flare_yellow`, `flare_blue` + `_seed` |

Posisi acak tidak bertumpuk: tiap prop berjarak minimal 1 m (`CLEARANCE`) dari jejak prop yang
ditaruh lebih dulu (urutan di `RANDOM_PROPS`). Karena itu posisi flare juga bergantung pada posisi
orange flare dan gate: untuk mengulang skenario persis, simpan seed **semua** prop.

```bash
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf                         # semua acak, seed dicetak di log
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf orange_flare_seed:=42   # posisi flare acak yang sama lagi
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf orange_flare:=30,-6     # flare di x,y tetap
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf nav_gate:=30            # gate di x = 30 (y tetap di garis)
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf nav_gate:=world         # pose di file world
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf flare_red:=40,3         # flare merah di x,y tetap
```

- Log launch: `[sim.launch] sauvc_arena: nav_gate di x=... y=... (acak, nav_gate_seed:=...)`.
  Simpan seed-nya kalau ingin mengulang skenario yang sama.
- Zona diatur di `RANDOM_PROPS` di `launch/sim.launch.py`. Prop acak baru: tambah entri di sana
  (nama = `<name>` include di world) dan dua argumen launch `<prop>` / `<prop>_seed`.
- Orange flare dan gate statis: tidak bergeser saat ditabrak (di lomba, menyentuh orange flare = abort).
- Flare merah/kuning/biru **dinamis**: pelat dasar berat yang tidak dibaut. Didorong AUV di bagian
  bawah → tiang bergeser; disenggol di bagian atas → tiang miring lalu tegak lagi. Bola golf jatuh
  dari dudukannya kalau tiang tersentak atau miring > 20°. Hambatan air lewat plugin Hydrodynamics.
  Ukuran, massa, dan hambatan diatur di `tools/generate_color_flares.py`, lalu jalankan
  `python3 src/sauvc_sim/tools/generate_color_flares.py`.

### Kamera depan & bawah

AUV membawa dua kamera seperti robot: Logitech C920 (depan) dan C922 (bawah), 640x480, 30 fps,
HFOV 70.42° di udara. Topic sama dengan robot, jadi node `vision` di `sauvc-27-win` bisa langsung
dipakai:

| Topic | frame_id | Arah |
| --- | --- | --- |
| `/camera/front/image_raw` | `front_camera_link` | depan (+x) |
| `/camera/bottom/image_raw` | `bottom_camera_link` | bawah, atas gambar = depan AUV |

**Pembiasan air.** Kamera di balik jendela datar housing: sinar dari air dibiaskan (Snell,
n = 1.333), sehingga di dalam air:

| | Udara | Air |
| --- | --- | --- |
| HFOV | 70.4° | **51.3°** |
| VFOV | 55.8° | **41.1°** |
| Diagonal | 82.8° | **59.5°** |

Objek di tengah gambar tampak ~1.33x lebih besar, dan pinggir gambar melengkung (pincushion).
ogre2 di Gazebo Harmonic tidak mendukung `<distortion>`, jadi sensor Gazebo merender pinhole
(`/sim/camera/*/image_pinhole`, HFOV 55.79°) dan `nodes/underwater_camera.py` memetakan ulang
setiap piksel dengan rumus Snell. Diverifikasi dengan render: tiang di sudut 5–25° jatuh di piksel
yang dihitung (selisih < 1 px). Konstanta (HFOV udara, n, resolusi) di `tools/camera_refraction.py`;
kalau diubah, samakan `horizontal_fov` di `models/sauvc_auv/model.sdf` dan parameter node.

```bash
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf                  # kamera nyala (default)
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf cameras:=false   # tanpa node pembiasan
ros2 run rqt_image_view rqt_image_view /camera/front/image_raw
```

- **fps kamera = 30 × real-time factor (RTF) simulasi.** RTF rendah → gambar patah-patah. Tanpa
  SITL, Gazebo lock-step menunggu SITL sehingga RTF ~0.2. Render memakai GPU NVIDIA lewat PRIME
  offload (`gpu:=auto`, default; `gpu:=default` untuk GPU bawaan). Di laptop RTX 2050 + Intel UHD,
  NVIDIA ~3x lebih cepat merender kamera daripada Intel.
- Posisi kamera **[CEK desain]**: mesh ROV v3 belum punya dudukan kamera. Depan tepat di depan
  tutup akrilik (x = 0.27, sumbu tabung), bawah di bawah struktur terbawah (x = 0.10, z = −0.255).
- `vision` di `sauvc-27-win` memakai `hfov_deg: 70.4` (nilai udara) untuk menghitung sudut ke objek.
  Di air, baik di sim maupun di robot, sudut sebenarnya lebih kecil; perlu dikoreksi dengan Snell
  atau kalibrasi kamera di dalam air.

### Efek air realistis

Di world arena, air tampil seperti kolam sungguhan: permukaan beriak dengan pantulan langit dan
kilau matahari, ubin dan nat, kaustik bergerak di lantai dan dinding, cahaya makin redup di bagian
dalam, kabut air kehijauan sesuai jarak, dan Snell's window kalau melihat ke atas dari bawah air.
Efek ini **visual saja**: fisika, gaya apung, dan lock-step SITL tidak berubah.

```bash
# Saat start (default true)
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf water_fx:=false

# Saat Gazebo sedang jalan (simulasi tidak boleh di-pause)
scripts/water_fx.sh on
scripts/water_fx.sh off
scripts/water_fx.sh status
```

- Hanya untuk world yang memakai `model://sauvc_water` (arena). Di `test_tank.sdf` flag diabaikan.
- Warna air, kekeruhan (`WATER_EXTINCTION`), riak, kaustik, dan ubin diatur di bagian "Efek air"
  `tools/generate_pool.py`, lalu jalankan ulang skrip itu. Arah matahari `SUN_DIR` harus sama
  dengan light `sun` di world.
- Batasan: kabut air dan kaustik hanya ada di kolam itu sendiri. AUV, gate, dan prop lain tetap
  memakai material biasa (tidak berkabut), dan lantai/dinding versi efek tidak menerima bayangan.
  Untuk tes vision, bandingkan hasil dengan efek nyala dan mati.

## Konvensi world

- Permukaan air **z = 0**. Benda di bawah z = 0 kena gaya apung.
- **x = 0 di dinding sisi dangkal**, x = 50 di dinding sisi dalam. **y = 0 di garis tengah** kolam,
  dinding di y = ±12.5.
- Profil lantai (rulebook Figure 5):

  | x (m)        | Bagian        | Kedalaman      |
  | ------------ | ------------- | -------------- |
  | 0 – 1.8      | dangkal       | 1.28 m         |
  | 1.8 – 19.3   | lantai miring | 1.28 → 2.0 m (2.36°) |
  | 19.3 – 50    | main arena    | 2.0 m          |

- 8 garis lane di lantai pada y = ±1.25, ±3.75, ±6.25, ±8.75, dari x = 2 sampai 48, diakhiri T.
- Ubah ukuran kolam di konstanta `src/sauvc_sim/tools/generate_pool.py`, lalu jalankan
  `python3 src/sauvc_sim/tools/generate_pool.py`.
- World ENU (+x timur). Heading SITL 0 = +y Gazebo; atur `SITL_LOCATION` heading sesuai pose spawn.
- Spawn misi kualifikasi: `ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf spawn:=qualification`
  (`qual_lane:=1|2|3`, default 2). AUV menempel dinding dangkal (x = 0.335, ujung belakang 3.5 mm dari
  dinding) menghadap +x ke `qual_gate_<lane>`; jalankan SITL dengan
  `SITL_LOCATION=1.3483,103.6831,0,90 scripts/run_sitl.sh`. Program: `mission_mode:=qualification`.
- Salin blok `<physics>` (step 1 ms) dan `<plugin>` world dari `sauvc_arena.sdf` ke world baru:
  lock-step ArduSub membutuhkannya.
- Prop arena dibuat sebagai model terpisah di `models/` (statis, kecuali flare merah/kuning/biru dan bola golfnya).

## Catatan uji (28 Nov 2026)

Gazebo ↔ ArduSub SITL tersambung (lock-step, MANUAL arm, menyelam sampai lantai, maju dan
geser ke arah yang benar). **Belum beres:** di ALT_HOLD AUV naik ke permukaan dan heading
berputar ~170°, kemungkinan tanda yaw thruster terbalik atau pembacaan kedalaman. Perlu dicek
sebelum dipakai untuk tes misi.
