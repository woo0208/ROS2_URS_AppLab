#!/usr/bin/env bash
# Builds both workspaces and runs the board-to-PC DDS tests on this machine, no hardware needed:
#   1. board/ros2_ws (ultrasonic_radar): PROJECT01 tests + URS RPC compatibility + recorded-scan replay
#   2. tests/dds/test_board_to_pc.launch.py: board radar_node -> UDP-only DDS (SUBNET) -> PC obstacle_monitor
# Real Wi-Fi/DDS between the UNO Q and the PC is a separate physical test (docs/TEST_REPORT.md §9).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"
BOARD_WS="$REPO_DIR/board/ros2_ws"
source_ros
[ -f /usr/include/msgpack.hpp ] || die "msgpack-cxx headers missing (libmsgpack-cxx-dev). Run: bash scripts/setup_pc.sh"

info "Building the PC workspace"
(cd "$WS_DIR" && colcon build --packages-select radar_ros2_pc --cmake-args -DCMAKE_BUILD_TYPE=Release) >/dev/null
info "Building and testing the board workspace (ultrasonic_radar)"
cd "$BOARD_WS"
colcon build --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
set +e
colcon test --event-handlers console_direct+ --return-code-on-test-failure
board_rc=$?
set -e
colcon test-result --test-result-base build/ultrasonic_radar --verbose || true

info "Board -> DDS -> PC integration test"
set +u; source "$WS_DIR/install/setup.bash"; source "$BOARD_WS/install/setup.bash"; set -u
export ROS_DOMAIN_ID="${RADAR_TEST_DOMAIN:-94}" RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4   # no shared memory: the network path two hosts would use
unset ROS_LOCALHOST_ONLY || true
export RADAR_FAKE_ROUTER="$BOARD_WS/build/ultrasonic_radar/fake_router"
export RADAR_URS_REPLAY="$BOARD_WS/src/ultrasonic_radar/test/recorded_capture2.urs.txt"
set +e
launch_test "$REPO_DIR/tests/dds/test_board_to_pc.launch.py"
dds_rc=$?
set -e
if [ $board_rc -eq 0 ] && [ $dds_rc -eq 0 ]; then
  info "ALL DDS TESTS PASSED"
else
  echo "DDS TESTS FAILED (board rc=$board_rc, integration rc=$dds_rc)" >&2
  exit 1
fi
