#!/usr/bin/env bash
# PC 쪽 자동 시험을 모두 빌드·실행합니다 (C++ gtest, Python pytest, launch 통합 시험).
# 하드웨어가 필요 없습니다: 통합 시험은 PC 안(localhost)의 가상 보드를 사용합니다.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"
source_ros
ros_local_only
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"   # 실행 중인 실제 세션과 시험 데이터가 섞이지 않도록 다른 ROS 도메인 번호 사용
cd "$WS_DIR"
colcon build --packages-select radar_ros2_pc --cmake-args -DBUILD_TESTING=ON
set +e
colcon test --packages-select radar_ros2_pc --event-handlers console_direct+ --return-code-on-test-failure
rc=$?
set -e
colcon test-result --test-result-base build/radar_ros2_pc --verbose || true
[ $rc -eq 0 ] && info "ALL TESTS PASSED" || echo "TESTS FAILED (rc=$rc)" >&2
exit $rc
