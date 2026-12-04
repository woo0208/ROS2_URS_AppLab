#!/usr/bin/env bash
# Build and run all automated tests on this PC, no hardware needed:
#   ultrasonic_radar (board): PROJECT01 tests, URS RPC compatibility, 45 recorded scans through mcu_sim
#   radar_ros2_pc (PC): gtest + pytest, and launch tests of the whole system (mcu_sim -> board radar_node
#   -> DDS -> obstacle_monitor): mock, recorded replay over UDPv4/SUBNET, router outage, live-board mode.
# Real Wi-Fi/DDS between the UNO Q and the PC is a separate physical test (docs/TEST_REPORT.md).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"
source_ros
ros_local_only
export ROS_DOMAIN_ID="${RADAR_TEST_DOMAIN:-77}"   # keep test traffic away from a running live session
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
colcon_pc build "${COLCON_PATHS[@]}" --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
set +e
colcon_pc test "${COLCON_PATHS[@]}" --event-handlers console_direct+ --return-code-on-test-failure
rc=$?
set -e
(cd "$WS_DIR" && colcon test-result --test-result-base build --verbose) || true
[ $rc -eq 0 ] && info "ALL TESTS PASSED" || echo "TESTS FAILED (rc=$rc)" >&2
exit $rc
