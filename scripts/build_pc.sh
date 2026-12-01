#!/usr/bin/env bash
# Build the external-PC ROS 2 workspace (pc/ros2_ws).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"
source_ros
command -v colcon >/dev/null || die "colcon missing. Run: bash scripts/setup_pc.sh"
python3 -c "import websockets" 2>/dev/null || die "python3-websockets missing. Run: bash scripts/setup_pc.sh"
cd "$WS_DIR"
info "Building in $WS_DIR"
colcon build --packages-select radar_ros2_pc --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
info "Build OK. Start everything with: bash scripts/run_pc.sh --host <UNO-Q-IP>   (or --mock)"
