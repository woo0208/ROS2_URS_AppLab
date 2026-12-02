#!/usr/bin/env bash
# One command to start the external-PC pipeline: receiver, obstacle monitor, CSV logging and RViz2.
#   bash scripts/run_pc.sh --host 192.168.0.194          # live data from the UNO Q App
#   bash scripts/run_pc.sh --mock [--scenario demo]      # synthetic data, no hardware needed
#   bash scripts/run_pc.sh --replay docs/evidence/powered_capture_2_long.json [--replay-speed 1] [--replay-loop]
#                                                         # RECORDED board data, labeled as replay in RViz2/CSV
# Options: --port N, --no-rviz, --csv-dir DIR, --scenario NAME, --faults LIST, extra args go to ros2 launch.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"

MODE=live HOST="${RADAR_BOARD_HOST:-}" PORT=8765 RVIZ=true CSV_DIR="${RADAR_CSV_DIR:-$REPO_DIR/pc/data}" SCENARIO=demo FAULTS=""
REPLAY_FILE="" REPLAY_SPEED=1.0 REPLAY_LOOP=false
EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --mock) MODE=mock ;;
    --host) HOST="$2"; shift ;;
    --port) PORT="$2"; shift ;;
    --no-rviz) RVIZ=false ;;
    --csv-dir) CSV_DIR="$2"; shift ;;
    --scenario) SCENARIO="$2"; shift ;;
    --faults) FAULTS="$2"; shift ;;
    --replay) MODE=replay; REPLAY_FILE="$2"; shift ;;
    --replay-speed) REPLAY_SPEED="$2"; shift ;;
    --replay-loop) REPLAY_LOOP=true ;;
    -h|--help) sed -n '2,8p' "$0"; exit 0 ;;
    *) EXTRA+=("$1") ;;
  esac
  shift
done

source_ws
ros_local_only
if [ "$RVIZ" = true ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  echo "WARNING: no DISPLAY/WAYLAND_DISPLAY (WSLg not active?). Starting without RViz2." >&2
  RVIZ=false
fi

if [ "$MODE" = live ]; then
  [ -n "$HOST" ] || die "Give the UNO Q address: --host <IP>  (shown in App Lab, or 'hostname -I' on the board)"
  if timeout 3 bash -c "exec 3<>/dev/tcp/$HOST/$PORT" 2>/dev/null; then
    info "UNO Q stream reachable at $HOST:$PORT"
  else
    echo "WARNING: cannot reach $HOST:$PORT yet. Is the App running (App Lab: Run)? Same Wi-Fi? The receiver will keep retrying." >&2
  fi
fi
if [ "$MODE" = replay ]; then
  [ -f "$REPLAY_FILE" ] || die "Recording not found: $REPLAY_FILE"
  REPLAY_FILE="$(cd "$(dirname "$REPLAY_FILE")" && pwd)/$(basename "$REPLAY_FILE")"
  info "Replaying RECORDED data from $REPLAY_FILE (not a live hardware session)"
fi
mkdir -p "$CSV_DIR"
info "mode=$MODE rviz=$RVIZ csv_dir=$CSV_DIR ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
ARGS=(mode:="$MODE" board_port:="$PORT" rviz:="$RVIZ" csv_output_dir:="$CSV_DIR" mock_scenario:="$SCENARIO")
[ -n "$HOST" ] && ARGS+=(board_host:="$HOST")
[ -n "$FAULTS" ] && ARGS+=(mock_faults:="$FAULTS")
[ "$MODE" = replay ] && ARGS+=(replay_file:="$REPLAY_FILE" replay_speed:="$REPLAY_SPEED" replay_loop:="$REPLAY_LOOP")
exec ros2 launch radar_ros2_pc radar_pc.launch.py "${ARGS[@]}" ${EXTRA[@]+"${EXTRA[@]}"}
