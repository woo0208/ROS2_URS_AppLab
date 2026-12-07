#!/usr/bin/env bash
# Build the external-PC ROS 2 workspace (pc/ros2_ws): obstacle_monitor (radar_ros2_pc) and the board
# package ultrasonic_radar (radar_node + mcu_sim, used on the PC for --mock / --replay and the tests).
#   bash scripts/build_pc.sh            # incremental
#   bash scripts/build_pc.sh --clean    # remove build/ install/ log/ first (needed once after the DDS-only change)
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"
source_ros
if [ "${1:-}" = "--clean" ]; then
  shift
  info "Removing build/ install/ log/ in $WS_DIR"
  rm -rf "$WS_DIR/build" "$WS_DIR/install" "$WS_DIR/log"
fi
info "Building radar_ros2_pc + ultrasonic_radar in $WS_DIR"
colcon_pc build "${COLCON_PATHS[@]}" --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
info "Build OK. Start with: bash scripts/run_pc.sh   (live UNO Q over DDS; or --mock / --replay FILE)"
