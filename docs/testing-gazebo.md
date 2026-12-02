# Tahapan Testing di Gazebo

Urutan tes AUV SAUVC 2027 di simulator: **Gazebo Harmonic + ArduSub SITL + MAVROS + `sauvc-27-win`**.
Kerjakan berurutan. Tahap berikutnya hanya berarti kalau tahap sebelumnya lulus: kalau arah thruster
salah, hasil tes misi juga tidak bisa dipercaya.

Status per 2 Desember 2026: tahap 1 sampai 4 pernah lulus (28 Nov). Tahap 5 punya masalah terbuka
(ALT_HOLD naik ke permukaan, heading berputar ~170°). Tahap 6 ke atas belum pernah dijalankan.

## Daftar isi

0. [Persiapan](#0-persiapan)
1. [Gazebo saja: world dan model](#1-gazebo-saja-world-dan-model)
2. [Gazebo saja: thruster satu per satu](#2-gazebo-saja-thruster-satu-per-satu)
3. [Gazebo ↔ ArduSub SITL](#3-gazebo--ardusub-sitl)
4. [MANUAL: arah gerak dan mixing](#4-manual-arah-gerak-dan-mixing)
5. [Sensor: kedalaman dan heading](#5-sensor-kedalaman-dan-heading)
6. [ALT_HOLD: menahan kedalaman dan heading](#6-alt_hold-menahan-kedalaman-dan-heading)
7. [MAVROS dan node `control`](#7-mavros-dan-node-control)
8. [Misi video penuh](#8-misi-video-penuh)
9. [Kill switch dan abort](#9-kill-switch-dan-abort)
10. [Arena: gate qualification](#10-arena-gate-qualification)
11. [Tahap nanti (belum bisa)](#11-tahap-nanti-belum-bisa)
12. [Rekam dan catat hasil](#12-rekam-dan-catat-hasil)
13. [Troubleshooting](#13-troubleshooting)

---

## Ringkasan

| # | Tahap | Yang dijalankan | Lulus kalau | Status |
|---|---|---|---|---|
| 0 | Persiapan | build, pytest | Build sukses, pytest `mission` lulus | - |
| 1 | World dan model | Gazebo | World dan AUV muncul, AUV tidak tenggelam / melesat | Lulus 28 Nov |
| 2 | Thruster satu per satu | Gazebo + `gz topic` | Tiap thruster mendorong ke arah yang diharapkan | - |
| 3 | Gazebo ↔ SITL | + SITL | Lock-step jalan, SITL menerima IMU, bisa arm | Lulus 28 Nov |
| 4 | MANUAL | + MAVProxy | Turun, maju, geser, putar ke arah yang benar | Lulus 28 Nov (yaw belum dicek) |
| 5 | Kedalaman dan heading | + MAVROS | `rel_alt` dan heading cocok dengan ground truth | **Belum** |
| 6 | ALT_HOLD | + MAVProxy | Kedalaman ± 0.1 m dan heading ± 5° selama 30 s | **Gagal 28 Nov** |
| 7 | Node `control` | + bringup | Setpoint → AUV bergerak ke arah yang benar | Belum |
| 8 | Misi video | + `mission` | Urutan state lengkap, kriteria PLAN.md terpenuhi | Belum |
| 9 | Kill dan abort | + `safety` | Dari state mana pun ke Killed, thruster netral | Belum |
| 10 | Gate qualification | world arena | Lewat di antara tiang tanpa menyentuh | Belum |

---

## 0. Persiapan

Lingkungan: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `~/ardupilot_gazebo/build`,
`~/ardupilot/build/sitl/bin/ardusub` (lihat [README.md](../README.md#environment)).

```bash
# Arena
cd ~/sauvc27-arena-of-champion
colcon build --symlink-install
source install/setup.bash

# Kode AUV
cd ~/sauvc-27-win/sauvc_ws
colcon build --symlink-install
source install/setup.bash

# Tes logika task tanpa simulator (harus lulus dulu)
cd ~/sauvc-27-win/sauvc_ws/src/mission
python3 -m pytest test/test_tasks.py -v
```

**Lulus kalau:** kedua build sukses, pytest `mission` lulus semua.

Aturan untuk semua tahap:

- **Jangan muat `firmware/ardusub_params/thruster_mapping.params` ke SITL.** Di SITL, channel
  output = nomor motor ArduSub (channel 0 → `thruster1_joint` = Motor1, dst.). Pemetaan pin MAIN
  hanya untuk Cube.
- Kalau parameter SITL kacau, mulai lagi dengan `scripts/run_sitl.sh -w`.
- Setiap tes yang bergerak: rekam rosbag (lihat [tahap 12](#12-rekam-dan-catat-hasil)).

---

## 1. Gazebo saja: world dan model

**Tujuan:** world dan model termuat, gaya apung masuk akal.

```bash
ros2 launch sauvc_sim sim.launch.py                          # test_tank.sdf
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf   # arena
```

Terminal lain:

```bash
ros2 topic hz /clock
ros2 topic echo /sim/ground_truth/odom --field pose.pose.position
```

| Cek | Lulus kalau |
|---|---|
| Log Gazebo | Tidak ada error `Unable to find uri`, `Failed to load system plugin` (kecuali ArduPilotPlugin menunggu SITL) |
| Tampilan | Kolam, lantai miring, garis lane, 3 gate qualification di x = 10 (arena), AUV di x = 30 |
| `/clock` | Ada dan naik |
| Posisi z AUV, diam 30 s | Pelan naik ke permukaan atau diam. **Tidak** tenggelam ke lantai, **tidak** melesat |
| Roll dan pitch | Kembali tegak sendiri (titik apung di atas titik berat) |

Catat laju naik/turun. Massa 16.2 kg dan inersia di `models/sauvc_auv/model.sdf` masih **perkiraan**;
setelah ada data timbang AUV sungguhan, ulangi tahap ini.

---

## 2. Gazebo saja: thruster satu per satu

**Tujuan:** memastikan sumbu dan tanda gaya tiap thruster di model, **tanpa** ArduSub. Kalau di sini
sudah salah, ArduSub tidak bisa memperbaikinya.

Gazebo jalan, SITL **belum** dijalankan (ArduPilotPlugin belum mengirim apa-apa, jadi topic
thruster bisa diisi manual). Beri gaya kecil, amati 2–3 detik, lalu kembalikan ke 0:

```bash
T=/model/sauvc_auv/joint/thruster1_joint/cmd_thrust
gz topic -t $T -m gz.msgs.Double -p 'data: 10'
gz topic -t $T -m gz.msgs.Double -p 'data: 0'
```

Ulangi untuk `thruster1_joint` sampai `thruster6_joint`. Amati gerak di GUI dan di
`/sim/ground_truth/odom` (kecepatan `twist.twist`).

| Thruster | Posisi (docs/architecture.md) | Gaya +10 N seharusnya |
|---|---|---|
| 1 | Horizontal depan kanan, 45° | Sesuai kolom Motor 1 di tabel mixing |
| 2 | Horizontal depan kiri, 45° | Sesuai kolom Motor 2 |
| 3 | Horizontal belakang kanan, 45° | Sesuai kolom Motor 3 |
| 4 | Horizontal belakang kiri, 45° | Sesuai kolom Motor 4 |
| 5 | Vertikal tengah kanan | Naik atau turun, plus sedikit roll |
| 6 | Vertikal tengah kiri | Arah vertikal sama dengan 5, roll berlawanan |

Acuan tanda: tabel **Mixing ArduSub** di `sauvc-27-win/docs/architecture.md` bagian "Susunan
thruster". Catat hasilnya di tabel tahap 12. Kalau ada yang terbalik, perbaiki di `model.sdf`
(arah sumbu joint), **bukan** dengan `MOT_n_DIRECTION` di SITL.

Juga cek **arah depan model**: dorongan "maju" harus menggerakkan AUV ke +x model. Arah depan
mesh ROV v3 masih asumsi (Fusion +Y = depan).

---

## 3. Gazebo ↔ ArduSub SITL

**Tujuan:** rantai lock-step jalan.

```bash
# Terminal 1
ros2 launch sauvc_sim sim.launch.py
# Terminal 2, setelah Gazebo jalan
scripts/run_sitl.sh
```

| Cek | Lulus kalau |
|---|---|
| Log Gazebo | `ArduPilotPlugin` tersambung ke 127.0.0.1:9002 |
| Konsol MAVProxy | `EKF3 IMU0 is using ...`, tidak ada `PreArm: ...` yang menetap setelah ~30 s |
| Waktu | Waktu sim Gazebo berjalan seiring SITL (pause Gazebo → SITL ikut berhenti) |
| Arm | `mode manual` lalu `arm throttle` berhasil |

Kalau `PreArm` gagal terus, catat pesannya dan lihat [tahap 13](#13-troubleshooting).

---

## 4. MANUAL: arah gerak dan mixing

**Tujuan:** setiap sumbu gerak ArduSub menggerakkan AUV ke arah yang benar.

Pakai konsol MAVProxy (sysid 255 = `SYSID_MYGCS` default, jadi override pasti diterima).
Channel RC ArduSub: 3 = naik-turun, 4 = yaw, 5 = maju, 6 = samping.

```text
mode manual
arm throttle
rc 3 1400        # turun
rc 3 1500
rc 5 1600        # maju
rc 5 1500
rc 6 1600        # geser kanan
rc 6 1500
rc 4 1600        # putar kanan (searah jarum jam dari atas)
rc 4 1500
disarm
```

Satu sumbu per percobaan, 3–5 detik, kembali ke 1500 sebelum sumbu berikutnya. Amati
`/sim/thruster/t1..t6` dan ground truth.

| Perintah | Thruster aktif | Gerak di ground truth (frame body) | Lulus |
|---|---|---|---|
| `rc 3 1400` turun | 5, 6 | z turun, roll/pitch kecil | |
| `rc 5 1600` maju | 1–4 | ke depan AUV, yaw tidak berubah | |
| `rc 6 1600` kanan | 1–4 | ke kanan AUV | |
| `rc 4 1600` putar kanan | 1–4 | yaw berkurang (ENU), heading SITL naik | |

Catatan: di ENU (Gazebo) putar searah jarum jam dari atas = yaw **berkurang**. Di NED (ArduSub)
heading **bertambah**. Ini sumber salah tanda yang paling sering; lihat tahap 5.

---

## 5. Sensor: kedalaman dan heading

**Tujuan:** angka yang dibaca ArduSub/MAVROS cocok dengan posisi sebenarnya. Tahap ini dipakai
untuk mendiagnosis masalah ALT_HOLD 28 Nov, dan sekaligus membuktikan masalah #2 di
`sauvc-27-win/PLAN.md` (`vfr_hud.altitude` vs `rel_alt`).

Tambah MAVROS (cara A, MAVProxy tetap jalan):

```bash
ros2 launch bringup bringup.launch.py fcu_url:=tcp://127.0.0.1:5762 use_cameras:=false kill_source:=sim
```

Bandingkan, saat diam di permukaan, lalu setelah turun ke ~0.8 m (MANUAL, `rc 3`):

```bash
ros2 topic echo /sim/ground_truth/odom --field pose.pose      # z dan quaternion (ENU)
ros2 topic echo /mavros/global_position/rel_alt               # m, negatif di bawah air
ros2 topic echo /mavros/vfr_hud --field altitude
ros2 topic echo /mavros/vfr_hud --field heading               # derajat, 0 = utara (+y Gazebo)
ros2 topic echo /mavros/imu/data --field angular_velocity
```

| Cek | Rumus pembanding | Lulus kalau |
|---|---|---|
| Kedalaman | `rel_alt` ≈ z ground truth | Selisih < 0.05 m, tanda sama (negatif di bawah air) |
| `vfr_hud.altitude` | catat saja | Dipakai untuk membuktikan masalah #2 PLAN.md |
| Heading | `heading` ≈ 90° − yaw ENU (derajat, mod 360) | Selisih < 3°. AUV spawn yaw 0 (+x, timur) → heading ≈ 90° |
| Arah heading | `rc 4 1600` (putar kanan) | Heading **naik** |
| `yaw_rate` IMU | `angular_velocity.z` saat putar kanan | Tidak nol; tanda dicatat (MAVROS: ENU/FLU, putar kanan = negatif) |

Kalau kedalaman atau heading terbalik, yang salah kemungkinan besar rotasi di ArduPilotPlugin
(`modelXYZToAirplaneXForwardZDown` / `gazeboXYZToNED` di `model.sdf`) atau sumbu IMU, bukan kode
`sauvc-27-win`. Perbaiki di sini dulu sebelum lanjut.

---

## 6. ALT_HOLD: menahan kedalaman dan heading

**Tujuan:** autopilot ArduSub stabil, karena `control` dan `mission` mengandalkan ALT_HOLD.

```text
mode manual
arm throttle
rc 3 1400            # turun sampai ~0.8 m
rc 3 1500
mode alt_hold
```

Diamkan 30 detik, lalu uji gangguan kecil (`rc 5 1600` 3 detik, `rc 4 1600` 2 detik, kembali ke 1500).

| Cek | Lulus kalau |
|---|---|
| Kedalaman diam 30 s | ± 0.1 m dari kedalaman saat masuk ALT_HOLD |
| Heading diam 30 s | ± 5°, tidak berputar sendiri |
| Setelah maju / putar | Kembali menahan kedalaman, heading baru ditahan |
| Thruster vertikal | `/sim/thruster/t5`, `t6` tidak jenuh (±50 N) terus-menerus |

**Masalah terbuka (28 Nov):** AUV naik ke permukaan dan heading berputar ~170°. Urutan cek:

1. Hasil tahap 5: tanda kedalaman dan heading sudah benar?
2. Hasil tahap 2: thruster vertikal mendorong ke arah yang dikira ArduSub?
3. Daya apung terlalu positif untuk ditahan 2 thruster vertikal? (tahap 1, cek gaya t5/t6)
4. Gain `PSC_*` / `ATC_*` SITL default dibuat untuk BlueROV2; catat kalau perlu diubah, simpan di
   `config/ardusub_gz.parm`.

---

## 7. MAVROS dan node `control`

**Tujuan:** setpoint dari `sauvc-27-win` diterjemahkan ke gerak yang benar.

Jalankan bringup seperti tahap 5 (`kill_source:=sim`). Cek dulu:

```bash
ros2 topic echo --once /mavros/state                  # connected: true
ros2 topic info -v /mavros/imu/data                   # subscriber control kompatibel (QoS)
ros2 topic hz /mavros/manual_control/send             # ~20 Hz dari control
```

Arm dan ALT_HOLD lewat ROS:

```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'ALT_HOLD'}"
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
```

Lalu kirim setpoint satu per satu ke `/control/setpoint` (`interfaces/MotionSetpoint`: heading,
kedalaman, surge, sway, mode). Mulai dari kedalaman saja, lalu heading, lalu surge, lalu sway.

| Setpoint | Lulus kalau |
|---|---|
| Kedalaman 0.8 m | Turun dan bertahan 0.8 ± 0.15 m (`rel_alt` dan ground truth) |
| Heading +90° | Putar kanan, berhenti tanpa berayun > 10° |
| Surge 0.4 | Maju ke arah depan AUV |
| Sway 0.4 | Geser ke kanan |
| Berhenti kirim setpoint | Setelah `setpoint_timeout_s` (0.5 s) stick netral |
| Disarm | Stick netral, thruster 0 |

Kalau `manual_control/send` terkirim tapi AUV tidak bergerak: ArduSub hanya menerima
MANUAL_CONTROL dari `SYSID_MYGCS`. Bandingkan dengan `system_id` MAVROS. **[CEK]**

---

## 8. Misi video penuh

**Tujuan:** `VideoTask` jalan dari awal sampai akhir di simulator.

Pakai **world arena** (`sauvc_arena.sdf`): AUV spawn di x = 30 (main arena, 2 m) menghadap +x,
masih ada ~20 m ke dinding. `test_tank.sdf` (12 m) bisa terlalu kecil untuk `forward_s` 8 s.

```bash
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf
scripts/run_sitl.sh
ros2 launch bringup bringup.launch.py fcu_url:=tcp://127.0.0.1:5762 use_cameras:=false kill_source:=sim
```

Mulai rosbag ([tahap 12](#12-rekam-dan-catat-hasil)), lalu lepas kill (mode `start_trigger: kill_release`):

```bash
ros2 topic pub --once /safety/sim_kill std_msgs/msg/Bool "{data: false}"
ros2 topic echo /mission/state
```

| Cek (dari rosbag + ground truth) | Lulus kalau |
|---|---|
| Urutan state | `Killed → Countdown → Dive → Video/Forward → Video/Turn → Video/Return → Video/Hold` |
| Countdown | 20 s (`countdown_s`), heading referensi tercatat |
| Dive | 0.8 ± 0.15 m menurut `rel_alt` **dan** ground truth, dalam 20 s |
| Forward | Lurus: perubahan heading < 10°, jarak tempuh dicatat (ground truth) |
| Turn | Searah jarum jam, total 180° ± 10° |
| Return | Kembali mendekati titik awal Forward; catat selisih posisi |
| Durasi | Gerak setelah Dive ≥ 20 s, seluruh aksi muat dalam 45 s |
| Tabrakan | Tidak menyentuh lantai atau dinding |

Jarak Forward di sim **tidak sama** dengan kolam (massa, gaya thruster, drag masih perkiraan).
Gunakan sim untuk logika dan arah, bukan untuk menyetel `forward_s` final.

---

## 9. Kill switch dan abort

**Tujuan:** dari state mana pun, kill membuat misi berhenti.

Ulangi tahap 8, lalu tekan kill di tiap state berikut (satu run per state):

```bash
ros2 topic pub --once /safety/sim_kill std_msgs/msg/Bool "{data: true}"
```

| Kill saat | Lulus kalau |
|---|---|
| Countdown | Ke `Killed`, tidak arm |
| Dive | Ke `Killed`, `/control/setpoint` berhenti, stick netral |
| Video/Turn | Sama |
| Video/Hold | Sama |
| Topic kill tidak dikirim > `kill_stale_s` | Dianggap kill aktif |

Di `kill_source:=sim`, Cube (SITL) **tidak** di-disarm otomatis (itu tugas Lua di Cube sungguhan).
Disarm lewat `/mavros/cmd/arming` dan catat bahwa disarm Lua belum teruji di sim.

---

## 10. Arena: gate qualification

**Tujuan:** AUV bisa lewat di antara tiang gate qualification. Tanpa kamera, ini hanya menguji
kemampuan maju lurus pada kedalaman tertentu, bukan deteksi gate.

Gate ada di x = 10, y = −8.33 / 0 / 8.33, lebar 1.5 m, tiang dari z = 0 sampai −1.0. Untuk tes ini,
salin `sauvc_arena.sdf` atau ubah sementara pose `sauvc_auv` ke depan gate, mis. `4 0 -0.2 0 0 0`
(menghadap +x ke `qual_gate_2`). Jangan commit perubahan pose ini sampai starting point
qualification resmi dibuat.

| Cek (ground truth) | Lulus kalau |
|---|---|
| Kedalaman saat lewat x = 10 | Antara −0.2 dan −0.9 m (di bawah pipa atas, di atas ujung tiang) |
| Posisi y saat lewat x = 10 | \|y\| < 0.73 − setengah lebar AUV |
| Kontak | Tidak ada kontak dengan `qual_gate_*` |

---

## 11. Tahap nanti (belum bisa)

Butuh sensor dan prop yang belum ada di arena (instruksi: world dulu, sensor menyusul).

| Tahap | Butuh | Nama topic (harus sama dengan `sauvc-27-win/docs/architecture.md`) |
|---|---|---|
| Vision di sim | Kamera depan dan bawah di `sauvc_auv` | `/camera/front/image_raw`, `/camera/bottom/image_raw` |
| GateTask | Kamera + gate misi + orange flare | `/vision/detections` |
| Sonar / anti tabrak | Sensor jarak | `/sonar/front`, `/sonar/left`, `/sonar/right` |
| Target Acquisition | Mat, 4 drum, bola | - |
| Flares | 3 flare warna | `/comms/flare_order` |
| Surfacing Square | Kotak 2 × 2 m | - |
| Misi lomba penuh | Semua di atas | Bandingkan dengan state machine di `architecture.md` bagian 5 |

---

## 12. Rekam dan catat hasil

Rekam setiap run tahap 4 ke atas:

```bash
mkdir -p ~/sim_bags && cd ~/sim_bags
ros2 bag record -o $(date +%Y%m%d_%H%M%S)_tahapN \
  /clock /sim/ground_truth/odom /sim/thruster/t1 /sim/thruster/t2 /sim/thruster/t3 \
  /sim/thruster/t4 /sim/thruster/t5 /sim/thruster/t6 \
  /mavros/state /mavros/global_position/rel_alt /mavros/vfr_hud /mavros/imu/data \
  /mavros/manual_control/send /control/setpoint /mission/state \
  /safety/kill_active /safety/abort
```

Log SITL (`.BIN`) tersimpan di `sitl/logs/`.

Template catatan (salin per sesi ke bagian **Riwayat** di bawah):

```markdown
### <tanggal> — tahap <N>
- Commit arena / sauvc-27-win: <hash> / <hash>
- World: <file>, pose spawn: <x y z yaw>
- Hasil: Lulus / Gagal
- Angka: <mis. kedalaman 0.78 m, heading error 4°>
- Masalah + dugaan penyebab:
- Rosbag: ~/sim_bags/<nama>
```

### Riwayat

#### 28 Nov 2026 — tahap 1–4, 6
- World: `test_tank.sdf`
- Hasil: tahap 1–4 lulus (lock-step, MANUAL arm, turun sampai lantai, maju dan geser benar).
  Tahap 6 gagal: di ALT_HOLD AUV naik ke permukaan, heading berputar ~170°.
- Dugaan: tanda yaw thruster terbalik atau pembacaan kedalaman. Belum didiagnosis.

---

## 13. Troubleshooting

| Gejala | Kemungkinan penyebab | Cek / solusi |
|---|---|---|
| SITL menunggu terus `Waiting for connection` | Gazebo belum jalan / belum `-r` | Jalankan Gazebo dulu; `sim.launch.py` sudah memakai `-r` |
| Gazebo sangat lambat | Lock-step 1 ms + GUI berat (mesh 211k face) | `gui:=false`, pantau RTF |
| `Unable to find uri model://...` | Belum `source install/setup.bash` | Source lagi, cek `GZ_SIM_RESOURCE_PATH` |
| AUV tenggelam ke lantai saat diam | Collision bukan box/sphere (`graded_buoyancy` mengabaikan cylinder), atau massa terlalu besar | Cek `model.sdf` |
| Gerak MANUAL benar tapi ALT_HOLD kacau | Tanda kedalaman/heading atau thruster vertikal | Tahap 5 dan 2 |
| `manual_control/send` tidak berpengaruh | `SYSID_MYGCS` ≠ sysid MAVROS, atau belum armed | `param show SYSID_MYGCS` di MAVProxy **[CEK]** |
| Gerak tidak sesuai urutan motor | `thruster_mapping.params` termuat di SITL | `scripts/run_sitl.sh -w` |
| `/mavros/state` `connected: false` | `fcu_url` salah | Cara A: `tcp://127.0.0.1:5762`; tanpa MAVProxy: `tcp://127.0.0.1:5760` |
| Heading sim beda 90° dari harapan | Heading 0 = +y Gazebo (utara), spawn yaw 0 = timur | Normal: heading ≈ 90° saat spawn |
