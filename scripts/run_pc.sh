#!/usr/bin/env bash
# One command to start the external-PC side: obstacle monitor (risk, approach, history, CSV) and RViz2.
#   bash scripts/run_pc.sh [--peer 192.168.0.194] [--domain 0]
#                                      # live: /scan from the UNO Q's radar_node over Wi-Fi/DDS
#   bash scripts/run_pc.sh --mock [--mock-speed 1]
#                                      # synthetic demo through a simulated MCU + the board's radar_node
#   bash scripts/run_pc.sh --replay docs/evidence/powered_capture_2_long.json [--replay-speed 1] [--replay-loop]
#                                      # RECORDED UNO Q scans (.json capture or .urs.txt), labeled as replay
#   bash scripts/run_pc.sh --survey [--mock]  # survey mode: 3 deg sketch (51 samples, ~4.7 s per sweep)
# Options: --no-rviz, --csv-dir DIR; other args go to ros2 launch (e.g. scan_timeout_s:=6.0).
# Board side for live data: App running in App Lab, then on the UNO Q: bash scripts/board_ros2.sh run
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"

SOURCE=board RVIZ=true CSV_DIR="${RADAR_CSV_DIR:-$REPO_DIR/pc/data}" PEERS=""
REPLAY_FILE="" REPLAY_SPEED=1.0 REPLAY_LOOP=false MOCK_SPEED=1.0 SURVEY=false
EXTRA=()
# 명령줄 옵션 읽기
while [ $# -gt 0 ]; do
  case "$1" in
    --mock) SOURCE=mock ;;
    --mock-speed) MOCK_SPEED="$2"; shift ;;
    --replay) SOURCE=replay; REPLAY_FILE="$2"; shift ;;
    --replay-speed) REPLAY_SPEED="$2"; shift ;;
    --replay-loop) REPLAY_LOOP=true ;;
    --survey) SURVEY=true ;;
    --peer) PEERS="${PEERS:+$PEERS;}$2"; shift ;;
    --domain) export ROS_DOMAIN_ID="$2"; shift ;;
    --dds) ;;   # the only transport now; accepted for old command lines
    --no-rviz) RVIZ=false ;;
    --csv-dir) CSV_DIR="$2"; shift ;;
    --host|--port|--scenario|--faults)
      die "$1 belonged to the removed WebSocket path. Live data now come over DDS: bash scripts/run_pc.sh [--peer <UNO-Q-IP>]" ;;
    -h|--help) sed -n '2,11p' "$0"; exit 0 ;;
    *) EXTRA+=("$1") ;;
  esac
  shift
done

# ROS 환경 불러오기 + DDS 설정 (실시간: 보드와 같은 서브넷, mock/replay: PC 내부만. 터미널에 남은 이전 설정은 덮어씀)
source_ws
if [ "$SOURCE" = board ]; then
  [ -n "$PEERS" ] && export ROS_STATIC_PEERS="$PEERS"
  ros_dds_subnet
  warn_if_wsl_nat
  info "DDS: ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW=$RMW_IMPLEMENTATION ROS_STATIC_PEERS='$ROS_STATIC_PEERS'"
  info "Board side: App running in App Lab, then on the UNO Q: bash scripts/board_ros2.sh run (same domain)"
else
  [ -n "$PEERS" ] && die "--peer is for the live board only"
  ros_local_only
fi
if [ "$RVIZ" = true ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  echo "WARNING: no DISPLAY/WAYLAND_DISPLAY (WSLg not active?). Starting without RViz2." >&2
  RVIZ=false
fi

ARGS=(source:="$SOURCE" rviz:="$RVIZ" csv_output_dir:="$CSV_DIR" survey:="$SURVEY")
case "$SOURCE" in
  mock) ARGS+=(mock_speed:="$MOCK_SPEED") ;;
  replay)
    [ -f "$REPLAY_FILE" ] || die "Recording not found: $REPLAY_FILE"
    REPLAY_FILE="$(cd "$(dirname "$REPLAY_FILE")" && pwd)/$(basename "$REPLAY_FILE")"
    if [[ "$REPLAY_FILE" == *.json ]]; then
      converted="$(mktemp -d)/$(basename "${REPLAY_FILE%.json}").urs.txt"
      python3 "$REPO_DIR/scripts/capture_to_urs.py" "$REPLAY_FILE" >"$converted"
      info "Converted $REPLAY_FILE -> $converted"
      REPLAY_FILE="$converted"
    fi
    info "Replaying RECORDED data from $REPLAY_FILE (not a live hardware session)"
    ARGS+=(replay_file:="$REPLAY_FILE" replay_speed:="$REPLAY_SPEED" replay_loop:="$REPLAY_LOOP") ;;
esac
mkdir -p "$CSV_DIR"
info "source=$SOURCE survey=$SURVEY rviz=$RVIZ csv_dir=$CSV_DIR ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
exec ros2 launch radar_ros2_pc radar_pc.launch.py "${ARGS[@]}" ${EXTRA[@]+"${EXTRA[@]}"}
