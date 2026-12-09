#!/usr/bin/env bash
# Preview & rekam kamera depan dan bawah Gazebo secara bersamaan ke 2 file terpisah.
# Tekan tombol R (di jendela OpenCV atau di terminal ini) untuk mulai/stop rekaman.
# Tekan Q atau Ctrl-C untuk keluar.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="${1:-${SAUVC_RECORD_DIR:-$HOME/sim_recordings}}"

set +u
source "$ROOT/install/setup.bash"
set -u

exec ros2 run sauvc_sim camera_recorder.py --ros-args \
  -p use_sim_time:=true \
  -p output_dir:="$OUT_DIR"
