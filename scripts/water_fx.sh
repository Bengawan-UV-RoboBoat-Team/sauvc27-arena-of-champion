#!/usr/bin/env bash
# Nyalakan / matikan efek air realistis di Gazebo yang SEDANG JALAN, tanpa restart.
#
#   scripts/water_fx.sh on       # air realistis (model sauvc_water_fx)
#   scripts/water_fx.sh off      # air polos (model sauvc_water)
#   scripts/water_fx.sh status
#   scripts/water_fx.sh on -w sauvc_arena   # pilih world kalau ada lebih dari satu
#
# Cara kerja: hapus model "water" lalu spawn ulang dengan model yang dipilih.
# Efek ini visual saja (tidak mengubah fisika / gaya apung).
# Untuk memilih saat start: ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf water_fx:=false
set -euo pipefail

usage() { sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

MODE="${1:-}"
[[ -z "$MODE" || "$MODE" == -h || "$MODE" == --help ]] && usage
shift
WORLD=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    -w|--world) WORLD="$2"; shift 2 ;;
    *) echo "argumen tidak dikenal: $1" >&2; usage 1 ;;
  esac
done

NAME=water

if [[ -z "$WORLD" ]]; then
  mapfile -t worlds < <(gz service -l 2>/dev/null | sed -n 's#^/world/\([^/]*\)/create$#\1#p' | sort -u)
  if [[ ${#worlds[@]} -eq 0 ]]; then
    echo "Gazebo tidak ditemukan. Jalankan dulu: ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf" >&2
    exit 1
  elif [[ ${#worlds[@]} -gt 1 ]]; then
    echo "Ada beberapa world (${worlds[*]}); pilih dengan -w <nama>" >&2
    exit 1
  fi
  WORLD="${worlds[0]}"
fi

current() {
  # nama model sumber dari entitas "water", lewat daftar visual scene
  local info
  info=$(gz service -s "/world/$WORLD/scene/info" --reqtype gz.msgs.Empty \
           --reptype gz.msgs.Scene --timeout 3000 --req '' 2>/dev/null || true)
  if grep -q 'name: "surface_top"' <<<"$info"; then echo on
  elif grep -q 'name: "water_surface"' <<<"$info"; then echo off
  else echo none
  fi
}

case "$MODE" in
  status) echo "world $WORLD: efek air $(current)"; exit 0 ;;
  on)  MODEL=sauvc_water_fx ;;
  off) MODEL=sauvc_water ;;
  *) usage 1 ;;
esac

if [[ "$(current)" == "$MODE" ]]; then
  echo "world $WORLD: efek air sudah $MODE"
  exit 0
fi

gz service -s "/world/$WORLD/remove" --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean \
  --timeout 3000 --req "name: \"$NAME\" type: MODEL" >/dev/null || true

# Penghapusan diproses di iterasi simulasi berikutnya; ulangi spawn sampai nama bebas.
for _ in $(seq 1 20); do
  sleep 0.3
  [[ "$(current)" == none ]] || continue
  gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
    --timeout 5000 \
    --req "sdf_filename: \"model://$MODEL\" name: \"$NAME\" allow_renaming: false" >/dev/null
  for _ in $(seq 1 20); do
    sleep 0.3
    if [[ "$(current)" == "$MODE" ]]; then
      echo "world $WORLD: efek air $MODE ($MODEL)"
      exit 0
    fi
  done
  break
done

echo "Gagal mengganti air. Simulasi di-pause? Penghapusan/spawn hanya diproses saat simulasi jalan." >&2
exit 1
