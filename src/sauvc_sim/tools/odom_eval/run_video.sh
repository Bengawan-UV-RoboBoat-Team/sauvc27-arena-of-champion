#!/usr/bin/env bash
# Uji localization_node (repo AUV) di Gazebo + ArduSub SITL dengan misi video, direkam ke bag.
#
#   run_video.sh <folder_output> [argumen tambahan localization_node, mis. -p flow_rate:=30.0]
#
# Menjalankan: arena (headless), SITL (tanpa MAVProxy), localization_node, bringup sim.launch.py
# mission_mode:=video, dan ros2 bag record. Berhenti 15 s setelah Video/Hold (atau 7 menit), lalu
# mematikan semua yang dijalankannya. ROS_DOMAIN_ID 88 dan GZ_PARTITION sendiri, supaya tidak
# bercampur dengan sim lain. Hasil: <folder>/bag (dibaca compare.py dan replay.py) + log.

OUT=$(realpath -m "$1"); shift
mkdir -p "$OUT"
ARENA=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)
AUV=${SAUVC_WIN:-$HOME/sauvc-27-win}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-88} GZ_PARTITION=odom_eval_$$
source "$ARENA/install/setup.bash"
setsid ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf gui:=false recorder:=false > "$OUT/sim.log" 2>&1 & SIM=$!
sleep 25
( cd "$ARENA" && exec setsid scripts/run_sitl.sh --no-mavproxy ) > "$OUT/sitl.log" 2>&1 & SITL=$!
sleep 25
source "$AUV/sauvc_ws/install/setup.bash"
setsid ros2 run localization localization_node --ros-args -p use_sim_time:=true \
  -p initial_xy:="[36.0, -11.79]" -p surface_z:=-0.063 "$@" > "$OUT/loc.log" 2>&1 & LOC=$!
rm -rf "$OUT/bag"
setsid ros2 bag record --use-sim-time -o "$OUT/bag" /camera/bottom/image_raw /mavros/imu/data \
  /mavros/global_position/rel_alt /mavros/state /sim/ground_truth/odom /localization/odom \
  /localization/flow > "$OUT/bag.log" 2>&1 & BAG=$!
setsid ros2 launch bringup sim.launch.py mission_mode:=video use_sim_time:=true \
  fcu_url:=tcp://127.0.0.1:5760 show_detections:=false detector:=hsv > "$OUT/bringup.log" 2>&1 & BR=$!
T0=$(date +%s)
while true; do
  if grep -q "Video/Hold" "$OUT/bringup.log"; then sleep 15; break; fi
  if (( $(date +%s) - T0 > 420 )); then echo "TIMEOUT"; break; fi
  sleep 3
done
# bag dulu (selagi /clock masih jalan), lalu node, SITL, Gazebo
kill -INT -- -$BAG 2>/dev/null; sleep 5; kill -TERM -- -$BAG 2>/dev/null
for p in $BR $LOC; do kill -INT -- -$p 2>/dev/null; done; sleep 5
kill -TERM -- -$SITL 2>/dev/null; kill -INT -- -$SIM 2>/dev/null; sleep 6
for p in $(pgrep -x ardusub); do kill -TERM "$p"; done
for g in $SIM $SITL $LOC $BR $BAG; do kill -KILL -- -$g 2>/dev/null; done
echo "selesai $(( $(date +%s) - T0 )) s, bag di $OUT/bag"
