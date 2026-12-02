#!/usr/bin/env bash
# 외부 PC 전체(수신 노드, 분석 노드, CSV 기록, RViz2)를 명령 한 줄로 실행합니다.
#   bash scripts/run_pc.sh --host 192.168.0.194          # UNO Q 앱의 실제 데이터 사용
#   bash scripts/run_pc.sh --mock [--scenario demo]      # 하드웨어 없이 가상 보드 사용
# 옵션: --port N, --no-rviz, --csv-dir 폴더, --scenario 이름, --faults 목록, 그 밖의 인자는 ros2 launch로 전달.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"

# 기본값 (환경 변수 RADAR_BOARD_HOST, RADAR_CSV_DIR 로도 지정 가능)
MODE=live HOST="${RADAR_BOARD_HOST:-}" PORT=8765 RVIZ=true CSV_DIR="${RADAR_CSV_DIR:-$REPO_DIR/pc/data}" SCENARIO=demo FAULTS=""
EXTRA=()
# 명령줄 옵션 읽기
while [ $# -gt 0 ]; do
  case "$1" in
    --mock) MODE=mock ;;
    --host) HOST="$2"; shift ;;
    --port) PORT="$2"; shift ;;
    --no-rviz) RVIZ=false ;;
    --csv-dir) CSV_DIR="$2"; shift ;;
    --scenario) SCENARIO="$2"; shift ;;
    --faults) FAULTS="$2"; shift ;;
    -h|--help) sed -n '2,6p' "$0"; exit 0 ;;
    *) EXTRA+=("$1") ;;
  esac
  shift
done

# ROS 환경 불러오기 + DDS를 PC 내부로 한정 (터미널에 남아 있던 이전 설정도 항상 덮어씀)
source_ws
ros_local_only
# 화면(WSLg)이 없으면 RViz2 없이 실행
if [ "$RVIZ" = true ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  echo "WARNING: no DISPLAY/WAYLAND_DISPLAY (WSLg not active?). Starting without RViz2." >&2
  RVIZ=false
fi

# 실제 모드: 시작 전에 보드 포트에 접속되는지 3초간 미리 확인 (안 돼도 수신 노드가 계속 재시도함)
if [ "$MODE" = live ]; then
  [ -n "$HOST" ] || die "Give the UNO Q address: --host <IP>  (shown in App Lab, or 'hostname -I' on the board)"
  if timeout 3 bash -c "exec 3<>/dev/tcp/$HOST/$PORT" 2>/dev/null; then
    info "UNO Q stream reachable at $HOST:$PORT"
  else
    echo "WARNING: cannot reach $HOST:$PORT yet. Is the App running (App Lab: Run)? Same Wi-Fi? The receiver will keep retrying." >&2
  fi
fi
mkdir -p "$CSV_DIR"
info "mode=$MODE rviz=$RVIZ csv_dir=$CSV_DIR ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
# ros2 launch 에 넘길 인자 구성. 값이 있는 옵션만 넘김 (빈 mock_faults:= 를 launch가 거부했던 문제 대응)
ARGS=(mode:="$MODE" board_port:="$PORT" rviz:="$RVIZ" csv_output_dir:="$CSV_DIR" mock_scenario:="$SCENARIO")
[ -n "$HOST" ] && ARGS+=(board_host:="$HOST")
[ -n "$FAULTS" ] && ARGS+=(mock_faults:="$FAULTS")
exec ros2 launch radar_ros2_pc radar_pc.launch.py "${ARGS[@]}" ${EXTRA[@]+"${EXTRA[@]}"}
