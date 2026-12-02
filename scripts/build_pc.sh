#!/usr/bin/env bash
# Build the external-PC ROS 2 workspace (pc/ros2_ws): C++17 nodes radar_ws_receiver + obstacle_monitor.
#   bash scripts/build_pc.sh            # incremental
#   bash scripts/build_pc.sh --clean    # remove build/ install/ log/ first (e.g. after the C++ migration)
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"
source_ros
command -v colcon >/dev/null || die "colcon missing. Run: bash scripts/setup_pc.sh"
[ -f /usr/include/boost/beast.hpp ] || die "Boost.Beast headers missing (libboost-dev). Run: bash scripts/setup_pc.sh"
[ -f /usr/include/boost/json.hpp ] || die "Boost.JSON missing (libboost-json-dev). Run: bash scripts/setup_pc.sh"
python3 -c "import websockets" 2>/dev/null || echo "WARNING: python3-websockets missing: --mock/--replay and the integration tests need it (setup_pc.sh)" >&2
cd "$WS_DIR"
if [ "${1:-}" = "--clean" ]; then
  shift
  info "Removing build/ install/ log/ in $WS_DIR"
  rm -rf build install log
fi
info "Building in $WS_DIR"
colcon build --packages-select radar_ros2_pc --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
info "Build OK. Start everything with: bash scripts/run_pc.sh --host <UNO-Q-IP>   (or --mock)"
