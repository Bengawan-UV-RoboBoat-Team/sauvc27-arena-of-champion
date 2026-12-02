# SAUVC 2027 Arena of Champion

Arena virtual SAUVC 2027 di **Gazebo Harmonic**, tersambung ke **ArduSub SITL** dan
workspace [`sauvc-27-win`](../sauvc-27-win) lewat MAVROS.

Status: **kolam arena 50 x 25 m sudah ada, props belum.** Sensor (kamera, sonar) menyusul.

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
    sauvc_arena.sdf    arena SAUVC 2027: kolam sudah, props TODO
  models/
    sauvc_pool/        kolam 50 x 25 m (DIBUAT OTOMATIS, jangan edit langsung)
    sauvc_water/       permukaan air polos (DIBUAT OTOMATIS)
    sauvc_water_fx/    air realistis (DIBUAT OTOMATIS, kecuali shader materials/programs/*.glsl)
    sauvc_auv/         AUV "ROV v3": mesh Fusion 360 (meshes/rov_v3.obj + .mtl), 6 thruster
                       frame Vectored + IMU + ArduPilotPlugin
                       (prop arena: gate, flare, drum, mat, ... nanti di sini juga)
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
