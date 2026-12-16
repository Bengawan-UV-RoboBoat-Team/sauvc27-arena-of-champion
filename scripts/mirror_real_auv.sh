#!/usr/bin/env bash
# Jalankan MAVROS kedua (/real/mavros -> Cube Orange asli) + mirror dari simulasi (/mavros).
# Lepas baling-baling sebelum menjalankan di darat!
#
# Contoh:
#   scripts/mirror_real_auv.sh
#   scripts/mirror_real_auv.sh scale:=0.3 fcu_url:=serial:///dev/ttyACM0:115200
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source "$ROOT/install/setup.bash"
set -u

exec ros2 launch sauvc_sim real_mirror.launch.py "$@"
