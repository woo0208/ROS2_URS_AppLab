#!/usr/bin/env bash
# PROJECT02 MCU 시뮬레이터(mcu_sim: 펌웨어의 urs_rpc.hpp, 녹화 실측 스캔) -> radar_node -> /scan 검증.
#   test_urs_pipeline.sh RADAR_NODE MCU_SIM CHECKER REPLAY.txt
set -euo pipefail
node=$1
router=$2
checker=$3
replay=$4
temp=$(mktemp -d)
node_pid=
router_pid=
finish() {
  if [[ -n "$node_pid" ]]; then kill "$node_pid" 2>/dev/null || true; wait "$node_pid" || true; fi
  if [[ -n "$router_pid" ]]; then kill "$router_pid" 2>/dev/null || true; wait "$router_pid" || true; fi
  if [[ $1 != 0 ]]; then cat "$temp"/*.log; fi
  rm -rf -- "$temp"
}
trap 'finish $?' EXIT
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=$((100 + $$ % 100))
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_STATIC_PEERS=
export ROS_LOG_DIR="$temp/ros"

# All 45 recorded scans at 8x (~164 ms period): every scan must arrive once, in order.
"$router" "$temp/router.sock" --urs "$replay" --speed 8 >"$temp/router.log" 2>&1 &
router_pid=$!
for ((i=0; i<40; i++)); do
  [[ -S "$temp/router.sock" ]] && break
  sleep 0.05
done
"$node" --check-firmware "$temp/router.sock" | tee "$temp/probe.log"
grep -q '150 deg / 15 deg / 11 samples' "$temp/probe.log"
"$node" --ros-args -p router_socket:="$temp/router.sock" -p csv_path:="$temp/board.csv" >"$temp/node.log" 2>&1 &
node_pid=$!
"$checker" "$replay" 44 6
kill "$node_pid"
wait "$node_pid" || true
node_pid=
# Board CSV (PROJECT01 format): 11 router rows per scan, no duplicate (scan, slot).
awk -F, 'NR > 1 { if ($1 != "router" || seen[$2,$3]++) bad=1; counts[$2]++ }
  END { for (id in counts) { if (counts[id] != 11) bad=1; full++ } exit !(full >= 44 && !bad) }' "$temp/board.csv"
