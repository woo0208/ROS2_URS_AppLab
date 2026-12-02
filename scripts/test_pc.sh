#!/usr/bin/env bash
# Build and run all automated PC tests (C++ gtest, Python pytest, launch integration tests).
# No hardware needed: integration tests use the mock and the recorded-data replay WebSocket
# sources on localhost.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"
source_ros
ros_local_only
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"   # keep test traffic away from a running live session
cd "$WS_DIR"
colcon build --packages-select radar_ros2_pc --cmake-args -DBUILD_TESTING=ON
set +e
colcon test --packages-select radar_ros2_pc --event-handlers console_direct+ --return-code-on-test-failure
rc=$?
set -e
colcon test-result --test-result-base build/radar_ros2_pc --verbose || true
[ $rc -eq 0 ] && info "ALL TESTS PASSED" || echo "TESTS FAILED (rc=$rc)" >&2
exit $rc
