#!/usr/bin/env bash
# ArduSub SITL dengan fisika dari Gazebo (--model JSON, UDP 9002 ke ArduPilotPlugin).
#
# Jalankan SETELAH Gazebo: ros2 launch sauvc_sim sim.launch.py
#
#   scripts/run_sitl.sh               # dengan MAVProxy (cara A di sauvc-27-win/docs/sitl.md)
#   scripts/run_sitl.sh --no-mavproxy # tanpa MAVProxy (cara B, MAVROS di tcp 5760)
#   scripts/run_sitl.sh -w            # hapus parameter tersimpan, kembali ke default
#
# Port sama dengan docgit s/sitl.md: MAVProxy di tcp 5760 -> udp 14550 (QGC),
# MAVROS di tcp 5762 (cara A). Argumen tambahan diteruskan ke sim_vehicle.py.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
VENV="${ARDUPILOT_VENV:-$HOME/venv-ardupilot}"
STATE_DIR="$ROOT/sitl"        # eeprom.bin, log, scripts/ (diabaikan git)
PARAMS="$ROOT/src/sauvc_sim/config/ardusub_gz.parm"
# Lokasi awal: Singapura (lat,lon,alt,heading). Heading 0 = AUV menghadap utara,
# yaitu sumbu +y Gazebo (world ENU). Sesuaikan heading dengan pose spawn di world.
LOCATION="${SITL_LOCATION:-1.3483,103.6831,0,0}"

if [[ -f "$VENV/bin/activate" ]]; then
  # shellcheck disable=SC1091
  source "$VENV/bin/activate"
fi
if [[ ! -x "$ARDUPILOT_DIR/build/sitl/bin/ardusub" ]]; then
  echo "ardusub belum di-build. Jalankan: cd $ARDUPILOT_DIR && ./waf configure --board sitl && ./waf sub" >&2
  exit 1
fi

mkdir -p "$STATE_DIR"
cd "$STATE_DIR"
exec "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" \
  -v ArduSub -f vectored --model JSON \
  --no-rebuild \
  --custom-location="$LOCATION" \
  --add-param-file="$PARAMS" \
  "$@"
