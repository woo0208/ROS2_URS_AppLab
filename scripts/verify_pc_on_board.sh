#!/usr/bin/env bash
# VERIFICATION ONLY - not needed on the external PC.
# Runs the PC scripts (build_pc.sh / test_pc.sh / run_pc.sh) on the UNO Q inside the
# verification image radar-ros2-verify:jazzy (= ros:jazzy-ros-base + python3-websockets,
# Ubuntu 24.04 arm64), with host networking so it can reach the App on the board's Wi-Fi IP.
#   bash scripts/verify_pc_on_board.sh build|test|run [args...]
set -euo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${RADAR_VERIFY_IMAGE:-radar-ros2-verify:jazzy}"
cmd="${1:-test}"; shift || true
docker run --rm --network host -u "$(id -u):$(id -g)" -e HOME=/tmp/home -e ROS_LOG_DIR=/tmp/home/ros_log \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}" -v "$REPO_DIR:$REPO_DIR" -w "$REPO_DIR" "$IMAGE" \
  bash -c 'mkdir -p "$HOME"; exec bash "scripts/$0_pc.sh" "$@"' "$cmd" "$@"
