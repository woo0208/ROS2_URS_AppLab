#!/usr/bin/env bash
# Run ON the UNO Q (Debian with Docker Compose), from the App folder. Adapted from PROJECT01 scripts/ros2.sh.
# Builds and starts the board-side ROS 2 Jazzy /scan publisher that the PC receives over Wi-Fi/DDS.
#   bash scripts/board_ros2.sh build            # image radar-ros2-board:jazzy
#   bash scripts/board_ros2.sh test             # build with the tests (CTest inside the build)
#   bash scripts/board_ros2.sh check-config     # docker compose config
#   bash scripts/board_ros2.sh check-router     # Router socket answers ($/reset)
#   bash scripts/board_ros2.sh check-firmware   # sketch serves URS RPC: "150 deg / 15 deg / 11 samples"
#   bash scripts/board_ros2.sh run [--ros-args -p csv_path:=/data/radar.csv]
#   bash scripts/board_ros2.sh mock             # synthetic /scan, no MCU
# DDS: ROS_DOMAIN_ID (0), ROS_AUTOMATIC_DISCOVERY_RANGE (SUBNET), ROS_STATIC_PEERS ('') must match the PC.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
COMPOSE=(docker compose -f board/docker-compose.yml)

action=${1:-}
if [[ -z "$action" ]]; then
  sed -n '2,12p' "$0" >&2
  exit 2
fi
shift

case "$action" in
  build)
    exec "${COMPOSE[@]}" build "$@" radar
    ;;
  test)
    exec "${COMPOSE[@]}" build "$@" --build-arg BUILD_TESTING=ON radar
    ;;
  check-config)
    exec "${COMPOSE[@]}" --profile mock config "$@"
    ;;
  run|check-router|check-firmware)
    export RADAR_ROUTER_SOCKET=${RADAR_ROUTER_SOCKET:-/var/run/arduino-router.sock}
    if [[ ! -S "$RADAR_ROUTER_SOCKET" ]]; then
      echo "Router socket unavailable: $RADAR_ROUTER_SOCKET (is the App running in App Lab?)" >&2
      exit 1
    fi
    export RADAR_ROUTER_GID=${RADAR_ROUTER_GID:-$(stat -Lc %g "$RADAR_ROUTER_SOCKET")}
    service=radar
    ;;
  mock)
    service=radar-mock
    ;;
  *)
    echo "unknown action: $action" >&2
    exit 2
    ;;
esac

mkdir -p board/data
export RADAR_UID=${RADAR_UID:-$(id -u)}
export RADAR_GID=${RADAR_GID:-$(id -g)}
case "$action" in
  check-router|check-firmware) set -- "--$action" "$@" ;;
  mock) set -- --ros-args -p mock:=true "$@" ;;
esac
exec "${COMPOSE[@]}" run --rm "$service" ros2 run ultrasonic_radar radar_node "$@"
