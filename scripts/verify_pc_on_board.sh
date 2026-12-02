#!/usr/bin/env bash
# 검증 전용 - 외부 PC에서는 필요 없습니다.
# 작업 중 PC를 쓸 수 없어서, PC용 스크립트(build_pc.sh / test_pc.sh / run_pc.sh)를 UNO Q 보드 안의
# 검증용 컨테이너 radar-ros2-verify:jazzy (= ros:jazzy-ros-base + python3-websockets, Ubuntu 24.04 arm64)
# 에서 그대로 실행하기 위해 만들었습니다. 호스트 네트워크를 써서 보드의 Wi-Fi IP로 앱에 접속합니다.
#   bash scripts/verify_pc_on_board.sh build|test|run [인자...]
set -euo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${RADAR_VERIFY_IMAGE:-radar-ros2-verify:jazzy}"
cmd="${1:-test}"; shift || true
docker run --rm --network host -u "$(id -u):$(id -g)" -e HOME=/tmp/home -e ROS_LOG_DIR=/tmp/home/ros_log \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}" -v "$REPO_DIR:$REPO_DIR" -w "$REPO_DIR" "$IMAGE" \
  bash -c 'mkdir -p "$HOME"; exec bash "scripts/$0_pc.sh" "$@"' "$cmd" "$@"
