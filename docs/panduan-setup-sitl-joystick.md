# Panduan Setup: dari Laptop Kosong sampai AUV Bergerak dengan Joystick (Gazebo + ArduSub SITL)

Panduan ini membawa Anda dari Ubuntu yang baru diinstal sampai AUV di arena Gazebo bisa
digerakkan dengan gamepad lewat ArduSub SITL. Kerjakan **berurutan dari atas ke bawah**.
Setiap bagian diakhiri **Cek**. Jangan lanjut ke bagian berikutnya sebelum Cek lulus.

Versi yang sudah terbukti jalan (laptop tim, Desember 2026):

| Komponen | Versi |
| --- | --- |
| OS | Ubuntu 24.04 LTS (Noble) |
| ROS 2 | Jazzy (`ros-jazzy-desktop`) |
| Gazebo | Harmonic, `gz sim` 8.x (dari paket `ros-jazzy-ros-gz`) |
| ArduPilot | commit `c56e344` (1 Sep 2026), binary `ardusub` SITL |
| ardupilot_gazebo | commit `082a0fe` (3 Apr 2026) |
| MAVROS | 2.16 (`ros-jazzy-mavros` + `ros-jazzy-mavros-extras`) |

---

## Daftar isi

0. [Gambaran sistem](#0-gambaran-sistem)
1. [Persiapan Ubuntu](#1-persiapan-ubuntu)
2. [Instal ROS 2 Jazzy](#2-instal-ros-2-jazzy)
3. [Instal Gazebo Harmonic (lewat ros_gz)](#3-instal-gazebo-harmonic-lewat-ros_gz)
4. [Instal MAVROS, joystick, dan paket ROS lain](#4-instal-mavros-joystick-dan-paket-ros-lain)
5. [Build ArduSub SITL](#5-build-ardusub-sitl)
6. [Build plugin ardupilot_gazebo](#6-build-plugin-ardupilot_gazebo)
7. [Clone dan build kedua repo tim](#7-clone-dan-build-kedua-repo-tim)
8. [Atur `~/.bashrc`](#8-atur-bashrc)
9. [Izin user (grup)](#9-izin-user-grup)
10. [Siapkan dan cek joystick](#10-siapkan-dan-cek-joystick)
11. [Cek akhir sebelum run pertama](#11-cek-akhir-sebelum-run-pertama)
12. [Menjalankan: Gazebo + SITL + teleop](#12-menjalankan-gazebo--sitl--teleop)
13. [Menggerakkan AUV dengan joystick](#13-menggerakkan-auv-dengan-joystick)
14. [Opsional: jendela kamera + status, QGroundControl](#14-opsional-jendela-kamera--status-qgroundcontrol)
15. [Menghentikan dengan benar](#15-menghentikan-dengan-benar)
16. [Troubleshooting](#16-troubleshooting)
17. [Ringkasan perintah (setelah semua setup selesai)](#17-ringkasan-perintah-setelah-semua-setup-selesai)

---

## 0. Gambaran sistem

```text
 Gamepad ─USB─► game_controller_node ──/joy──► teleop ──/mavros/manual_control/send──► MAVROS
                     (paket joy)               (sauvc-27-win)                            │ tcp 5762
                                                                                          ▼
 Gazebo Harmonic ◄──── UDP 9002 (JSON, lock-step) ────► ArduSub SITL ── tcp 5760 ──► MAVProxy
  arena + AUV + ArduPilotPlugin                          (ardupilot)                    │ udp 14550
  │                                                                                     ▼
  └─ ros_gz_bridge ─► /clock, /sim/ground_truth/odom, /sim/thruster/t1..t6, kamera   QGC (opsional)
```

- **Gazebo** menghitung fisika (air, gaya apung, thruster) dan mengirim IMU ke ArduSub.
- **ArduSub SITL** adalah firmware Cube yang dijalankan di laptop. Ia membalas dengan perintah
  PWM 6 thruster. Gazebo dan SITL berjalan **lock-step**: kalau salah satu berhenti, yang lain ikut menunggu.
- **MAVROS** menjembatani ArduSub ke ROS 2.
- **teleop** (repo `sauvc-27-win`) membaca `/joy` dan mengirim MANUAL_CONTROL ke ArduSub.

Dua repo yang dipakai, **diletakkan berdampingan di home**:

| Repo | Lokasi | Isi |
| --- | --- | --- |
| `sauvc27-arena-of-champion` | `~/sauvc27-arena-of-champion` | Arena Gazebo, model AUV, skrip SITL |
| `sauvc-27-win` | `~/sauvc-27-win` | Program AUV: MAVROS config, teleop, control, mission, vision |

Tiga program yang harus dibuat/diunduh di luar repo:

| Program | Lokasi wajib (default skrip) |
| --- | --- |
| ArduPilot (ArduSub SITL) | `~/ardupilot` |
| venv Python ArduPilot (MAVProxy) | `~/venv-ardupilot` |
| Plugin ardupilot_gazebo | `~/ardupilot_gazebo` (hasil build di `~/ardupilot_gazebo/build`) |

Kalau memakai lokasi lain, atur env `ARDUPILOT_DIR`, `ARDUPILOT_VENV`, `ARDUPILOT_GAZEBO_DIR`.

---

## 1. Persiapan Ubuntu

### 1.1 Spesifikasi minimal

- Ubuntu **24.04** (bukan 22.04: ROS 2 Jazzy hanya untuk 24.04). Instal native, bukan VM, supaya GPU terpakai.
- RAM ≥ 8 GB (16 GB disarankan), ruang kosong ≥ 30 GB (ArduPilot + build ± 5 GB, ROS ± 5 GB).
- GPU: laptop hybrid Intel + NVIDIA disarankan memakai driver NVIDIA proprietary
  (launch otomatis memakai NVIDIA lewat PRIME offload, ~3x lebih cepat merender kamera).

### 1.2 Update sistem dan alat dasar

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y git curl wget build-essential cmake python3-pip software-properties-common \
  lsb-release gnupg xterm tmux
```

### 1.3 Locale UTF-8 (syarat ROS 2)

```bash
locale                                    # harus ada UTF-8
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

### 1.4 Driver NVIDIA (kalau laptop punya GPU NVIDIA)

```bash
ubuntu-drivers devices                    # lihat driver yang direkomendasikan
sudo ubuntu-drivers install               # pasang yang "recommended"
sudo reboot
```

**Cek:** `nvidia-smi -L` menampilkan nama GPU (mis. `NVIDIA GeForce RTX 2050`).
Tanpa GPU NVIDIA langkah ini dilewati; launch otomatis memakai GPU bawaan.

---

## 2. Instal ROS 2 Jazzy

```bash
# Aktifkan repo universe
sudo add-apt-repository -y universe

# Repo ROS 2 (paket ros2-apt-source mengatur kunci + sources)
sudo apt update && sudo apt install -y curl
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# ROS 2 Jazzy desktop + alat build
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools python3-colcon-common-extensions python3-rosdep

# rosdep (sekali per laptop)
sudo rosdep init          # kalau muncul "already exists", abaikan
rosdep update
```

**Cek:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 --help | head -3                     # perintah ros2 dikenali
printenv ROS_DISTRO                       # jazzy
```

---

## 3. Instal Gazebo Harmonic (lewat ros_gz)

Gazebo Harmonic dipasang **lewat paket ROS** (`ros-jazzy-ros-gz`). Paket ini membawa Gazebo
versi vendor di `/opt/ros/jazzy/opt/...`. **Jangan** memasang paket `gz-harmonic` dari repo OSRF
bersamaan, supaya tidak ada dua versi Gazebo.

```bash
sudo apt install -y ros-jazzy-ros-gz
```

**Cek:**

```bash
source /opt/ros/jazzy/setup.bash
gz sim --versions                         # 8.x
which gz                                  # /opt/ros/jazzy/opt/gz_tools_vendor/bin/gz
gz sim -v 3 shapes.sdf                    # jendela Gazebo terbuka dengan beberapa bentuk; tutup lagi
```

---

## 4. Instal MAVROS, joystick, dan paket ROS lain

```bash
# MAVROS + plugin tambahan (vfr_hud, debug_value dipakai sauvc-27-win)
sudo apt install -y ros-jazzy-mavros ros-jazzy-mavros-extras ros-jazzy-mavros-msgs

# Dataset GeographicLib. WAJIB: tanpa ini MAVROS crash saat start
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh

# Cyclone DDS (dipakai semua terminal, wajib untuk kamera)
sudo apt install -y ros-jazzy-rmw-cyclonedds-cpp

# Joystick (game_controller_node ada di paket joy)
sudo apt install -y ros-jazzy-joy

# Lihat gambar kamera + stream kamera untuk jendela operator (opsional tapi disarankan)
sudo apt install -y ros-jazzy-rqt-image-view ros-jazzy-web-video-server

# Python untuk node kamera arena
sudo apt install -y python3-opencv python3-numpy
```

**Cek:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg list | grep -E '^(mavros|mavros_extras|joy|ros_gz_sim|ros_gz_bridge|rmw_cyclonedds_cpp)$'
# harus 6 baris
ls /usr/share/GeographicLib/geoids/       # ada egm96-5.pgm
```

---

## 5. Build ArduSub SITL

### 5.1 Clone ArduPilot

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git ~/ardupilot
cd ~/ardupilot
# Opsional, supaya sama persis dengan versi yang sudah dites tim:
git checkout c56e34434b && git submodule update --init --recursive
```

### 5.2 Pasang prasyarat ArduPilot

```bash
cd ~/ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y
```

Skrip ini memasang compiler, membuat venv Python **`~/venv-ardupilot`** (berisi MAVProxy dan
pymavlink), dan menambah beberapa baris ke `~/.profile` / `~/.bashrc`.

**Setelah selesai: logout lalu login lagi** (atau reboot). Tanpa ini PATH dan grup belum aktif.

### 5.3 Build binary ArduSub

```bash
cd ~/ardupilot
source ~/venv-ardupilot/bin/activate
./waf configure --board sitl
./waf sub                                 # 5–15 menit pertama kali
deactivate
```

**Cek:**

```bash
ls -l ~/ardupilot/build/sitl/bin/ardusub              # file ada
~/venv-ardupilot/bin/mavproxy.py --version            # MAVProxy tercetak
```

> Kalau suatu saat source ArduPilot di-update (`git pull`), ulangi `./waf sub`. Skrip
> `run_sitl.sh` memakai `--no-rebuild`, jadi ia **tidak** mem-build ulang sendiri.

---

## 6. Build plugin ardupilot_gazebo

Plugin ini (`libArduPilotPlugin.so`) yang menyambungkan Gazebo ke ArduSub lewat UDP 9002.

### 6.1 Dependensi

```bash
sudo apt install -y rapidjson-dev libopencv-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl
```

Tidak perlu `libgz-sim8-dev` dari repo OSRF: plugin di-build terhadap Gazebo vendor ROS
(`/opt/ros/jazzy/opt/gz_sim_vendor`), asal ROS sudah di-source sebelum `cmake`.

### 6.2 Clone dan build

```bash
git clone https://github.com/ArduPilot/ardupilot_gazebo.git ~/ardupilot_gazebo
cd ~/ardupilot_gazebo
# Opsional, versi yang sudah dites: git checkout 082a0fe

source /opt/ros/jazzy/setup.bash          # PENTING: supaya cmake menemukan gz-sim8 vendor
export GZ_VERSION=harmonic
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
make -j$(nproc)
```

**Cek:**

```bash
ls ~/ardupilot_gazebo/build/libArduPilotPlugin.so     # file ada
grep gz-sim8_DIR ~/ardupilot_gazebo/build/CMakeCache.txt
# harus menunjuk ke /opt/ros/jazzy/opt/gz_sim_vendor/lib/cmake/gz-sim8
```

Kalau `cmake` gagal dengan `Could not find gz-sim8`: ROS belum di-source di terminal itu.
Hapus folder `build`, source `/opt/ros/jazzy/setup.bash`, ulangi 6.2.

---

## 7. Clone dan build kedua repo tim

### 7.1 Clone

```bash
cd ~
git clone https://github.com/Bengawan-UV-RoboBoat-Team/sauvc27-arena-of-champion.git
git clone https://github.com/Bengawan-UV-RoboBoat-Team/sauvc-27-win.git
```

Nama folder **harus persis** `~/sauvc27-arena-of-champion` dan `~/sauvc-27-win` (dokumen dan
perintah di repo memakai path ini).

### 7.2 Build program AUV (`sauvc-27-win`)

Build dilakukan di folder **`sauvc_ws`**, bukan di root repo.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/sauvc-27-win/sauvc_ws
rosdep install --from-paths src --ignore-src -y       # memasang dependensi yang belum ada
colcon build --symlink-install
```

### 7.3 Build arena (`sauvc27-arena-of-champion`)

Build dilakukan di **root repo** arena.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/sauvc27-arena-of-champion
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

**Cek** (di terminal yang sama):

```bash
source ~/sauvc-27-win/sauvc_ws/install/setup.bash
source ~/sauvc27-arena-of-champion/install/setup.bash
ros2 pkg list | grep -E '^(sauvc_sim|bringup|teleop|interfaces)$'      # 4 baris
ros2 pkg prefix sauvc_sim                                               # .../sauvc27-arena-of-champion/install/sauvc_sim
echo $GZ_SIM_RESOURCE_PATH | tr ':' '\n' | grep sauvc_sim               # .../share/sauvc_sim/models
```

`colcon build` muncul `Summary: N packages finished` tanpa `failed`. Warning `stderr output`
boleh diabaikan selama tidak ada `failed`.

### 7.4 Kapan perlu build ulang

Berkat `--symlink-install`, mengubah isi file `.py`, `.yaml`, `.sdf` yang **sudah ada** tidak perlu
build ulang (cukup restart launch). Build ulang kalau: menambah file baru, mengubah `package.xml`,
`setup.py`, `CMakeLists.txt`, atau message di `interfaces/msg`. Setelah `git pull`, selalu build ulang.

---

## 8. Atur `~/.bashrc`

Buka `~/.bashrc` (`nano ~/.bashrc`) dan tambahkan di **paling bawah**:

```bash
# --- ROS 2 Jazzy ---
source /opt/ros/jazzy/setup.bash

# --- Gazebo + plugin ArduPilot ---
export GZ_VERSION=harmonic
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH

# --- Workspace tim (sauvc paling akhir supaya diprioritaskan) ---
source ~/sauvc27-arena-of-champion/install/setup.bash
source ~/sauvc-27-win/sauvc_ws/install/setup.bash

# --- DDS: sama di SEMUA terminal dan SEMUA mesin ---
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=27
```

Catatan:

- Kalau ada workspace lain (mis. VRX, roboboat), source workspace itu **sebelum** dua baris
  workspace tim. Jangan source `/opt/ros/jazzy/setup.bash` lagi **setelah** workspace tim: itu
  menimpa urutan prioritas.
- `ROS_DOMAIN_ID=27` dan `RMW_IMPLEMENTATION` **wajib sama** di semua terminal, termasuk terminal
  `ros2 topic echo`. Kalau berbeda, topic tidak saling terlihat tanpa pesan error.
- `GZ_SIM_SYSTEM_PLUGIN_PATH` sebenarnya juga ditambahkan oleh `sim.launch.py`; menaruhnya di
  `.bashrc` membantu kalau menjalankan `gz sim` langsung.

Terapkan:

```bash
source ~/.bashrc          # atau tutup semua terminal, buka terminal baru
```

**Cek:**

```bash
echo $RMW_IMPLEMENTATION $ROS_DOMAIN_ID     # rmw_cyclonedds_cpp 27
echo $GZ_VERSION                            # harmonic
ros2 pkg list | grep -c -E '^(sauvc_sim|teleop)$'   # 2
```

---

## 9. Izin user (grup)

```bash
sudo usermod -aG dialout,video,input $USER
```

- `dialout`: port serial Cube (untuk robot asli; tidak dipakai SITL, tapi sekalian).
- `video`: webcam.
- `input`: membaca joystick di `/dev/input/*` (kadang tanpa ini gamepad tidak terbaca).

**Logout lalu login lagi** (grup baru hanya aktif di sesi baru).

**Cek:** `groups` memuat `dialout video input`.

---

## 10. Siapkan dan cek joystick

Gamepad yang didukung: Xbox, PlayStation (DualShock/DualSense), Logitech F310 (saklar belakang
di **X**), atau gamepad generik yang dikenali SDL (contoh: SHANWAN Android Gamepad yang dipakai tim).

### 10.1 Colok dan deteksi

**Colok gamepad tanpa menyentuh stik.** Gamepad murah (SHANWAN) menyimpan titik tengah stik saat
dicolok; kalau stik tersentuh saat itu, stik terbaca miring terus dan AUV bergerak sendiri saat arm.

```bash
ls /dev/input/by-id/ | grep -i joy          # ada entri ...-joystick / ...-event-joystick
ros2 run joy joy_enumerate_devices          # gamepad muncul dengan ID (biasanya 0)
```

Kalau ada lebih dari satu gamepad, catat ID yang benar (dipakai sebagai `joy_device:=<ID>`).

### 10.2 Cek nomor axis dan tombol

Terminal 1:

```bash
ros2 run joy game_controller_node
```

Terminal 2:

```bash
ros2 topic echo /joy
```

Pakai `game_controller_node`, **bukan** `joy_node`: hanya `game_controller_node` yang memberi nomor
seragam untuk semua merek. Bandingkan dengan tabel ini (`sauvc-27-win/sauvc_ws/src/bringup/config/teleop.yaml`):

| Gerakkan / tekan | Harus berubah | Nilai |
| --- | --- | --- |
| Stik kiri ke kiri | `axes[0]` | +1 |
| Stik kiri ke atas | `axes[1]` | +1 |
| Stik kanan ke kiri | `axes[2]` | +1 |
| Stik kanan ke atas | `axes[3]` | +1 |
| A / Silang | `buttons[0]` | 1 |
| B / Lingkaran | `buttons[1]` | 1 |
| X / Kotak | `buttons[2]` | 1 |
| Back / Select / Share | `buttons[4]` | 1 |
| LB / L1 | `buttons[9]` | 1 |
| D-pad atas | `buttons[11]` | 1 |
| D-pad bawah | `buttons[12]` | 1 |

**Lulus kalau:**

- Saat stik dilepas, `axes[0..3]` semuanya ≈ 0 (|nilai| < 0.05). Kalau tidak: cabut gamepad, colok
  lagi **tanpa menyentuh stik**, ulangi.
- Semua baris tabel cocok. Kalau nomor berbeda (gamepad tidak standar), ubah nomor di `teleop.yaml`
  (`axis_*`, `button_*`) — tidak perlu build ulang.

Hentikan kedua terminal (Ctrl-C).

---

## 11. Cek akhir sebelum run pertama

Jalankan di terminal baru. Semua harus lulus.

```bash
echo $RMW_IMPLEMENTATION $ROS_DOMAIN_ID                       # rmw_cyclonedds_cpp 27
ls ~/ardupilot/build/sitl/bin/ardusub                         # ada
ls ~/venv-ardupilot/bin/activate                              # ada
ls ~/ardupilot_gazebo/build/libArduPilotPlugin.so             # ada
ros2 pkg list | grep -E '^(sauvc_sim|bringup|teleop|mavros|joy)$' | wc -l   # 5
ls /usr/share/GeographicLib/geoids/egm96-5.pgm                # ada
ros2 run joy joy_enumerate_devices                            # gamepad terdeteksi
```

Pastikan juga tidak ada sisa proses dari percobaan lama:

```bash
pgrep -a -f 'gz sim|ardusub|mavproxy|mavros_node' || echo "bersih"
```

Kalau ada, tutup terminalnya dengan Ctrl-C. (Kalau terminal aslinya sudah hilang:
`pkill -f ardusub; pkill -f mavproxy; pkill -f 'gz sim'`.)

---

## 12. Menjalankan: Gazebo + SITL + teleop

Butuh **3 terminal**. Urutannya penting: **Gazebo → SITL → teleop**.
Saran: pakai `tmux` atau tab terminal supaya ketiganya mudah dipantau.

### 12.1 Terminal 1 — Gazebo arena

```bash
cd ~/sauvc27-arena-of-champion
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf
```

Variasi yang berguna:

| Tujuan | Tambahkan |
| --- | --- |
| Laptop berat / RTF rendah | `water_fx:=false` (air polos, fisika sama) |
| Tanpa jendela Gazebo | `gui:=false` |
| Tanpa kamera (paling ringan) | `cameras:=false` |
| Kolam uji kecil 12 x 8 m | ganti `world:=sauvc_arena.sdf` dengan tanpa argumen `world` (default `test_tank.sdf`) |
| Spawn di depan gate kualifikasi | `spawn:=qualification` (lihat 12.2: SITL harus pakai heading 90) |

**Tunggu sampai:**

- Jendela Gazebo terbuka, kolam dan AUV terlihat. AUV di starting zone (x = 36, y = −11.8),
  menghadap +y.
- Log memuat `[sim.launch] GPU render: NVIDIA (PRIME offload)` (atau `default` tanpa NVIDIA).
- Tidak ada error `Unable to find uri` atau `Failed to load system plugin [ArduPilotPlugin]`.
- Jendela kecil **SAUVC Gazebo Cameras** boleh muncul (perekam kamera; tidak perlu diapa-apakan).

Di titik ini simulasi **terlihat diam/patah-patah**: normal. Gazebo menunggu SITL (lock-step).

### 12.2 Terminal 2 — ArduSub SITL

Jalankan **setelah** jendela Gazebo terbuka.

```bash
cd ~/sauvc27-arena-of-champion
scripts/run_sitl.sh
```

- Skrip mengaktifkan `~/venv-ardupilot`, menjalankan `sim_vehicle.py -v ArduSub -f vectored --model JSON`,
  memuat `src/sauvc_sim/config/ardusub_gz.parm`, dan menyimpan state di `sitl/` (eeprom, log).
- Terminal ini menjadi **prompt MAVProxy** (`MANUAL>`). Satu jendela xterm kecil berjudul **ArduSub**
  juga terbuka: itu proses simulatornya, **jangan ditutup**.
- **Hanya untuk `spawn:=qualification`:** jalankan dengan heading 90:
  `SITL_LOCATION=1.3483,103.6831,0,90 scripts/run_sitl.sh`.
- Run pertama, atau kalau parameter kacau: `scripts/run_sitl.sh -w` (hapus parameter tersimpan).

**Tunggu sampai** di terminal 2 muncul (bisa 10–60 detik, karena Gazebo lebih lambat dari waktu nyata):

```text
EKF3 IMU0 initialised
EKF3 IMU0 tilt alignment complete
EKF3 IMU0 origin set
```

Setelah itu Gazebo mulai bergerak: AUV pelan naik ke permukaan dan mengapung (apung bersih kecil
positif, itu normal).

**Cek:** di log Gazebo (terminal 1) tidak ada lagi pesan menunggu koneksi ArduPilot; di prompt MAVProxy
ketik `status` → ada data. Pesan `PreArm: ...` yang **menetap lebih dari ~30 detik** setelah origin set
dicatat (lihat [Troubleshooting](#16-troubleshooting)).

### 12.3 Terminal 3 — teleop (MAVROS + joystick)

```bash
ros2 launch bringup teleop.launch.py fcu_url:=tcp://127.0.0.1:5762 sim:=true
```

- `fcu_url:=tcp://127.0.0.1:5762`: MAVROS ke SITL lewat port kedua (port 5760 sudah dipakai MAVProxy).
- `sim:=true`: memuat `mavros_sim.yaml` (`conn_timeout` 15 s). Tanpa ini, karena Gazebo lambat,
  MAVROS berulang kali menganggap koneksi putus dan arm/ganti mode gagal.
- Gamepad bukan ID 0: tambah `joy_device:=1`.

**Tunggu dan pastikan log memuat:**

```text
[teleop] SIMULASI (SITL): fcu_url tcp://127.0.0.1:5762
... teleop siap. Tombol 9 = arm/disarm, tombol 4 = disarm darurat
... joystick masuk: N axis, M tombol
... (MAVROS) CON: Got HEARTBEAT, connected. FCU: ArduPilot
```

**Cek** di terminal ke-4 (opsional tapi disarankan untuk run pertama):

```bash
ros2 topic echo --once /mavros/state              # connected: true, armed: false, mode: MANUAL
ros2 topic hz /joy                                # ~20 Hz
ros2 topic echo /mavros/manual_control/send       # x,y,r = 0, z = 500 (netral) selama disarmed
```

> **Jangan** menjalankan `bringup sim.launch.py` atau `bringup.launch.py` bersamaan dengan teleop,
> dan **jangan** menyalakan joystick di QGroundControl. Semuanya mengirim MANUAL_CONTROL dan ArduSub
> tidak bisa membedakan sumbernya.

---

## 13. Menggerakkan AUV dengan joystick

### 13.1 Peta kontrol

**Stik** (hanya diteruskan saat **armed**):

| Input | Arah | Gerakan |
| --- | --- | --- |
| Stik kiri | atas / bawah | naik / turun (heave) |
| Stik kiri | kiri / kanan | putar kiri / kanan (yaw) |
| Stik kanan | atas / bawah | maju / mundur (surge) |
| Stik kanan | kiri / kanan | geser kiri / kanan (sway) |

**Tombol:**

| Tombol | Fungsi |
| --- | --- |
| **LB / L1** | Tekan sekali = arm, tekan lagi = disarm |
| **Back / Select / Share** | Disarm darurat (selalu disarm) |
| **A / Silang** | Mode MANUAL (thruster langsung mengikuti stik) |
| **B / Lingkaran** | Mode STABILIZE (roll/pitch/heading ditahan) |
| **X / Kotak** | Mode ALT_HOLD (kedalaman + heading ditahan ArduSub) |
| **D-pad atas / bawah** | Gain +0.25 / −0.25 (0.25 … 1.0, awal 0.5) |

Stik penuh pada gain 1.0 ≈ PWM 1300/1700 (ArduSub mengalikan lagi dengan `JS_GAIN_DEFAULT` 0.5).

### 13.2 Urutan run pertama (cek arah dulu di MANUAL)

1. **Lepas semua stik.**
2. Tekan **A** → log `mode MANUAL diminta` lalu `mode MANUAL: diterima`; `/mavros/state` → `mode: MANUAL`.
3. Tekan **D-pad bawah** sekali → log `gain 0.25`.
4. Tekan **LB** → log `arm diminta` lalu `arm: diterima`; `/mavros/state` → `armed: true`.
   Kalau muncul `arm: DITOLAK ArduSub`, baca alasannya di prompt MAVProxy (terminal 2), biasanya `PreArm: ...`.
   Kalau thruster langsung berputar padahal stik dilepas → **Back** (disarm), lalu lihat 10.1 (colok ulang).
5. Gerakkan **satu sumbu sekali waktu**, 3–5 detik, lalu lepas:

   | Stik | Di Gazebo AUV harus |
   | --- | --- |
   | Kiri ke bawah | turun (menyelam) |
   | Kiri ke atas | naik |
   | Kanan ke atas | maju ke arah depan AUV |
   | Kanan ke kanan | geser ke kanan AUV |
   | Kiri ke kanan | putar kanan (searah jarum jam dilihat dari atas) |

   Pantau angka di terminal lain:

   ```bash
   ros2 topic echo /mavros/rc/out                          # PWM 6 thruster (1500 = diam)
   ros2 topic echo /mavros/global_position/rel_alt         # kedalaman (negatif = di bawah air)
   ros2 topic echo /mavros/global_position/compass_hdg     # heading
   ros2 topic echo /sim/ground_truth/odom --field pose.pose.position   # posisi sebenarnya
   ```

6. Kalau satu arah terbalik (mis. stik kanan atas tapi mundur): ubah `invert_<sumbu>` di
   `~/sauvc-27-win/sauvc_ws/src/bringup/config/teleop.yaml`, Ctrl-C terminal 3, jalankan lagi 12.3.

### 13.3 Mengemudi dengan ALT_HOLD (lebih mudah)

1. Di MANUAL, turunkan AUV dengan stik kiri ke bawah sampai `rel_alt` ≈ −0.8 m, lepas stik.
2. Tekan **X** → `mode: ALT_HOLD`. AUV menahan kedalaman dan heading sendiri.
3. Kemudikan dengan stik kanan (maju/geser) dan stik kiri kiri/kanan (putar). Stik kiri atas/bawah
   mengubah kedalaman target.
4. Naikkan gain dengan **D-pad atas** kalau gerakan terlalu pelan.

> Bisa juga langsung **X** sebelum arm; ALT_HOLD di permukaan juga jalan. Tapi untuk run pertama
> di laptop baru, lakukan dulu 13.2 di MANUAL supaya arah stik terbukti benar.

### 13.4 Selesai menggerakkan

Tekan **LB** (atau **Back**) → log `disarm: diterima`, `armed: false`. Thruster netral, AUV mengapung ke permukaan.

---

## 14. Opsional: jendela kamera + status, QGroundControl

### 14.1 Jendela kamera depan/bawah + blok status di terminal

Ganti perintah terminal 3 di 12.3 dengan dua terminal ini:

```bash
# Terminal 3: teleop TANPA pembaca joystick, dengan stream kamera Gazebo
ros2 launch bringup teleop.launch.py fcu_url:=tcp://127.0.0.1:5762 sim:=true use_joy:=false stream:=true

# Terminal 4: pembaca joystick + 2 jendela kamera + status (armed, mode, gerak, kedalaman, heading)
ros2 launch bringup operator.launch.py host:=localhost
```

Butuh `ros-jazzy-web-video-server` (bagian 4). Kamera Gazebo hanya ~5–10 fps kalau RTF < 1; normal.
Tutup: **q** / **Esc** di jendela kamera, lalu Ctrl-C.

Lihat gambar mentah saja: `ros2 run rqt_image_view rqt_image_view /camera/front/image_raw`.

### 14.2 QGroundControl (memantau)

```bash
sudo apt install -y libfuse2
# Unduh QGroundControl-x86_64.AppImage dari qgroundcontrol.com ke ~/Downloads
chmod +x ~/Downloads/QGroundControl-x86_64.AppImage
~/Downloads/QGroundControl-x86_64.AppImage
```

- QGC otomatis tersambung lewat UDP 14550 (dari MAVProxy) beberapa detik setelah SITL jalan.
- **Wajib:** Vehicle Setup → Joystick → *Enable joystick input* **tidak** dicentang.
- PWM thruster: Analyze Tools → MAVLink Inspector → `SERVO_OUTPUT_RAW` (`servo1..6_raw`).

---

## 15. Menghentikan dengan benar

Urutan kebalikan dari menyalakan:

1. **Disarm** (LB atau Back).
2. Terminal 3 (dan 4): Ctrl-C.
3. Terminal 2 (SITL): Ctrl-C. Jendela xterm ArduSub ikut tertutup.
4. Terminal 1 (Gazebo): Ctrl-C. Kalau jendela perekam kamera sedang merekam, tekan **R** dulu supaya file tersimpan.

Cek tidak ada sisa: `pgrep -a -f 'gz sim|ardusub|mavproxy|mavros_node' || echo bersih`.

---

## 16. Troubleshooting

### Setup / build

| Gejala | Penyebab | Solusi |
| --- | --- | --- |
| `ros2: command not found` | ROS belum di-source | Bagian 8, lalu `source ~/.bashrc` |
| `cmake` ardupilot_gazebo: `Could not find ... gz-sim8` | ROS belum di-source saat `cmake` | `rm -rf ~/ardupilot_gazebo/build`, source ROS, ulangi 6.2 |
| `ardusub belum di-build` saat `run_sitl.sh` | Langkah 5.3 belum / gagal | `cd ~/ardupilot && source ~/venv-ardupilot/bin/activate && ./waf configure --board sitl && ./waf sub` |
| `ModuleNotFoundError: pymavlink` / `mavproxy.py not found` | venv tidak ada di `~/venv-ardupilot` | Ulangi 5.2 lalu logout/login; atau `export ARDUPILOT_VENV=<lokasi venv>` |
| `Package 'sauvc_sim' not found` / `bringup not found` | Workspace belum di-build / di-source | Bagian 7 dan 8 |
| `colcon build` gagal karena dependensi | `rosdep install` belum dijalankan | `rosdep install --from-paths src --ignore-src -y` di folder build yang sesuai |

### Gazebo

| Gejala | Penyebab | Solusi |
| --- | --- | --- |
| `Unable to find uri[model://sauvc_...]` | `install/setup.bash` arena belum di-source | `source ~/sauvc27-arena-of-champion/install/setup.bash`, cek `echo $GZ_SIM_RESOURCE_PATH` |
| `Failed to load system plugin [ArduPilotPlugin]` | `.so` tidak ditemukan | Cek `ls ~/ardupilot_gazebo/build/libArduPilotPlugin.so`; lokasi lain: `export ARDUPILOT_GAZEBO_DIR=<path>` |
| Gazebo sangat lambat (RTF < 0.2) | GUI + kamera + efek air berat | `water_fx:=false`, `cameras:=false`, atau `gui:=false`. Pastikan log `GPU render: NVIDIA` |
| Layar Gazebo hitam / crash saat render | Driver GPU | Coba `gpu:=default`; cek `nvidia-smi` |
| AUV tidak bergerak sama sekali sebelum SITL jalan | Lock-step menunggu SITL | Normal. Jalankan terminal 2 |

### SITL

| Gejala | Penyebab | Solusi |
| --- | --- | --- |
| SITL terus `Waiting for connection` / tidak ada `EKF3 ... origin set` | Gazebo belum jalan, atau world tanpa ArduPilotPlugin | Jalankan Gazebo dulu, pakai world dari repo ini |
| `PreArm: ...` menetap | EKF belum siap / parameter tersimpan lama | Tunggu 30 s; kalau tetap, Ctrl-C lalu `scripts/run_sitl.sh -w` |
| Gerak tidak sesuai arah motor | Parameter `thruster_mapping.params` (Cube) termuat ke SITL | **Jangan** muat parameter Cube ke SITL. `scripts/run_sitl.sh -w` |
| Jendela xterm ArduSub hilang | Tertutup | Ctrl-C terminal 2, jalankan lagi; restart terminal 3 juga |

### MAVROS / teleop / joystick

| Gejala | Penyebab | Solusi |
| --- | --- | --- |
| Log teleop `mode ...: DITOLAK` / `arm: DITOLAK` | ArduSub menolak (PreArm, EKF belum siap) | Baca pesan di prompt MAVProxy; tunggu `EKF3 IMU0 origin set` |
| `/mavros/state` `connected: false` | `fcu_url` salah atau SITL belum siap | `fcu_url:=tcp://127.0.0.1:5762`; tunggu `EKF3 IMU0 origin set` |
| MAVROS spam `VER: broadcast request timeout` | `fcu_url` ke 5760 padahal MAVProxy jalan | Pakai 5762 |
| MAVROS crash `GeographicLib exception` | Dataset belum dipasang | `sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh` |
| `plugin_allowlist pattern 'debug_value' does not match` | `mavros_extras` belum dipasang | `sudo apt install ros-jazzy-mavros-extras` |
| `arm/disarm: belum tersambung ke ArduSub` | MAVROS belum `connected` | Lihat dua baris di atas |
| Arm/mode kadang gagal, `connected` berkedip | Lupa `sim:=true`, Gazebo lambat | Tambah `sim:=true` |
| `joystick masuk` tidak pernah muncul | Gamepad tidak terbaca | `ros2 run joy joy_enumerate_devices`; grup `input` (bagian 9); `joy_device:=<ID>` |
| Thruster bergerak saat arm padahal stik dilepas | Titik tengah stik salah (SHANWAN) | Back (disarm), cabut gamepad, colok lagi **tanpa menyentuh stik**, cek `/joy` ≈ 0 |
| Stik digerakkan tapi `manual_control/send` tetap netral | Belum armed, atau `/joy` berhenti > 0.5 s | Cek `armed: true`, `ros2 topic hz /joy` |
| `manual_control/send` berubah tapi AUV diam | Sumber MANUAL_CONTROL lain (control / QGC joystick) bentrok | Matikan `bringup sim.launch.py` dan joystick QGC |
| Arah gerak terbalik | Pemetaan axis gamepad | Ubah `invert_<sumbu>` di `teleop.yaml`, restart terminal 3 |
| `ros2 topic echo` tidak melihat topic padahal node jalan | `ROS_DOMAIN_ID` / `RMW_IMPLEMENTATION` beda antar terminal | `echo $RMW_IMPLEMENTATION $ROS_DOMAIN_ID` di setiap terminal |

### Sisa proses

Gazebo/SITL lama yang masih hidup membuat run baru aneh (port bentrok, dua Gazebo). Selalu cek
`pgrep -a -f 'gz sim|ardusub|mavproxy|mavros_node'` sebelum mulai.

---

## 17. Ringkasan perintah (setelah semua setup selesai)

```bash
# Terminal 1 — Gazebo
cd ~/sauvc27-arena-of-champion
ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf          # + water_fx:=false kalau berat

# Terminal 2 — ArduSub SITL (setelah Gazebo terbuka; tunggu "EKF3 IMU0 origin set")
cd ~/sauvc27-arena-of-champion
scripts/run_sitl.sh

# Terminal 3 — MAVROS + joystick + teleop
ros2 launch bringup teleop.launch.py fcu_url:=tcp://127.0.0.1:5762 sim:=true
```

Lalu: lepas stik → **A** (MANUAL) atau **X** (ALT_HOLD) → **LB** (arm) → kemudikan →
**LB** (disarm) → Ctrl-C terminal 3, 2, 1.

Dokumen terkait:

- [README.md](../README.md) — isi arena, argumen launch, konvensi world.
- [testing-gazebo.md](testing-gazebo.md) — tahapan tes (thruster, ALT_HOLD, misi).
- `~/sauvc-27-win/docs/panduan-run.md` bagian 6 dan 8 — detail teleop dan operator.
- `~/sauvc-27-win/docs/sitl.md` — SITL tanpa Gazebo, port, QGC / Mission Planner.
