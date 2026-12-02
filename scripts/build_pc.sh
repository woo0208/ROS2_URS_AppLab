#!/usr/bin/env bash
# 외부 PC용 ROS 2 작업 공간(pc/ros2_ws)을 빌드합니다. 설치(setup_pc.sh) 다음에 한 번 실행하세요.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"
source_ros
command -v colcon >/dev/null || die "colcon missing. Run: bash scripts/setup_pc.sh"
python3 -c "import websockets" 2>/dev/null || die "python3-websockets missing. Run: bash scripts/setup_pc.sh"
cd "$WS_DIR"
info "Building in $WS_DIR"
colcon build --packages-select radar_ros2_pc --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
info "Build OK. Start everything with: bash scripts/run_pc.sh --host <UNO-Q-IP>   (or --mock)"
