#!/usr/bin/env bash
# Jazzy에서 Mock과 Unix 소켓 경로를 각각 두 스캔씩 구독해 검증한다.
set -euo pipefail
node=$1
subscriber=$2
router=$3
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

"$node" --ros-args -p mock:=true -p csv_path:="$temp/mock.csv" >"$temp/mock.log" 2>&1 &
node_pid=$!
"$subscriber"
kill "$node_pid"
wait "$node_pid"
node_pid=
awk -F, 'NR > 1 && $1 == "mock" { counts[$2]++; if (!$6) invalid[$2]++ }
  END { for (id in counts) if (counts[id] == 13 && invalid[id] == 2) full++; exit !(full >= 2) }' "$temp/mock.csv"

"$router" "$temp/router.sock" --timeout >"$temp/router.log" 2>&1 &
router_pid=$!
for ((i=0; i<40; i++)); do
  [[ -S "$temp/router.sock" ]] && break
  sleep 0.05
done
"$node" --check-firmware "$temp/router.sock"
"$node" --ros-args -p router_socket:="$temp/router.sock" -p rpc_timeout_ms:=150 \
  -p csv_path:="$temp/bridge.csv" >"$temp/bridge.log" 2>&1 &
node_pid=$!
"$subscriber"
kill "$node_pid"
wait "$node_pid"
node_pid=
grep -q 'Connection timed out' "$temp/bridge.log"
awk -F, 'NR > 1 { if ($1 != "router" || seen[$2,$3]++) bad=1; counts[$2]++ }
  END { for (id in counts) { if (counts[id] != 13) bad=1; full++ } exit !(full >= 2 && !bad) }' "$temp/bridge.csv"
