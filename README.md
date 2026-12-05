# SAUVC 2027 Arena of Champion

Arena virtual SAUVC 2027 di **Gazebo Harmonic**, tersambung ke **ArduSub SITL** dan
workspace [`sauvc-27-win`](../sauvc-27-win) lewat MAVROS.

Status: **kolam arena 50 x 25 m, gate navigasi, dan orange flare sudah ada, props lain belum.** Sensor (kamera, sonar) menyusul.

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
    sauvc_arena.sdf    arena SAUVC 2027: kolam, starting zone, gate qualification, gate navigasi, orange flare; props lain TODO
  models/
    sauvc_pool/        kolam 50 x 25 m (DIBUAT OTOMATIS, jangan edit langsung)
    sauvc_water/       permukaan air polos (DIBUAT OTOMATIS)
    sauvc_water_fx/    air realistis (DIBUAT OTOMATIS, kecuali shader materials/programs/*.glsl)
    sauvc_auv/         AUV "ROV v3": mesh Fusion 360 (meshes/rov_v3.obj + .mtl), 6 thruster
                       frame Vectored + IMU + ArduPilotPlugin
    sauvc_orange_flare/ orange flare 150 cm, diameter 15 cm, pemberat di lantai (posisi diacak launch)
    sauvc_nav_gate/    gate navigasi 150 x 150 cm, warna 2024, kotak dasar PVC 2022 (posisi diacak launch)
                       (prop arena lain: flare R/Y/B, drum, mat, ... nanti di sini juga)
  config/
    bridge.yaml        ros_gz_bridge: /clock, /sim/ground_truth/odom, /sim/thruster/t1..t6
    ardusub_gz.parm    parameter tambahan ArduSub SITL
  launch/sim.launch.py
  tools/generate_pool.py   ukuran kolam & tampilan air -> models/sauvc_pool, sauvc_water, sauvc_water_fx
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

### Posisi prop acak (orange flare, gate navigasi)

Di world arena, setiap launch menaruh prop ini di posisi acak dalam zona rulebook (Figure 5).
z otomatis = tinggi lantai di posisi x.

| Prop | Zona | Argumen |
| --- | --- | --- |
| Orange flare | 4–8 m dari dinding sisi starting zone (y = −8.5 … −4.5), x = 10.5 … 49.5 (batas qualification arena sampai dinding kanan, margin 0.5 m) | `orange_flare`, `orange_flare_seed` |
| Gate navigasi | Garis ~12 m dari dinding sisi starting zone (y = −0.5), sepanjang main arena 28 m dari dinding kanan: x = 23 … 49 (margin 1 m). AUV lewat searah +y, tiang merah di −x | `nav_gate`, `nav_gate_seed` |

```bash
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf                         # semua acak, seed dicetak di log
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf orange_flare_seed:=42   # posisi flare acak yang sama lagi
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf orange_flare:=30,-6     # flare di x,y tetap
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf nav_gate:=30            # gate di x = 30 (y tetap di garis)
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf nav_gate:=world         # pose di file world
```

- Log launch: `[sim.launch] sauvc_arena: nav_gate di x=... y=... (acak, nav_gate_seed:=...)`.
  Simpan seed-nya kalau ingin mengulang skenario yang sama.
- Zona diatur di `RANDOM_PROPS` di `launch/sim.launch.py`. Prop acak baru: tambah entri di sana
  (nama = `<name>` include di world) dan dua argumen launch `<prop>` / `<prop>_seed`.
- Semua prop statis: tidak bergeser saat ditabrak (di lomba, menyentuh orange flare = abort).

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
- Salin blok `<physics>` (step 1 ms) dan `<plugin>` world dari `sauvc_arena.sdf` ke world baru:
  lock-step ArduSub membutuhkannya.
- Prop arena dibuat sebagai model terpisah di `models/` (statis kecuali bola).

## Catatan uji (28 Nov 2026)

Gazebo ↔ ArduSub SITL tersambung (lock-step, MANUAL arm, menyelam sampai lantai, maju dan
geser ke arah yang benar). **Belum beres:** di ALT_HOLD AUV naik ke permukaan dan heading
berputar ~170°, kemungkinan tanda yaw thruster terbalik atau pembacaan kedalaman. Perlu dicek
sebelum dipakai untuk tes misi.
