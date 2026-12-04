#!/usr/bin/env bash
# Install what the external PC needs (Ubuntu 24.04 / WSL2, ROS 2 Jazzy). Idempotent.
#   bash scripts/setup_pc.sh            # install missing packages (uses sudo)
#   bash scripts/setup_pc.sh --check    # only report what is missing
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common_pc.sh"

CHECK_ONLY=0
[ "${1:-}" = "--check" ] && CHECK_ONLY=1

. /etc/os-release
[ "${VERSION_CODENAME:-}" = "noble" ] || echo "WARNING: expected Ubuntu 24.04 (noble), found ${PRETTY_NAME:-unknown}" >&2
if grep -qi microsoft /proc/version 2>/dev/null; then
  info "WSL2 detected: --mock/--replay work in any networking mode; live DDS from the UNO Q needs mirrored networking"
fi

# obstacle_monitor (rclcpp) + the board package that is also built on the PC for --mock/--replay and
# the tests (radar_node, mcu_sim: msgpack-cxx; laser_geometry for the PROJECT01 tests).
PKGS=(build-essential cmake libmsgpack-cxx-dev python3-colcon-common-extensions python3-pytest python3-yaml
      ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-sensor-msgs ros-jazzy-visualization-msgs ros-jazzy-diagnostic-msgs
      ros-jazzy-tf2-ros ros-jazzy-ament-cmake-gtest ros-jazzy-ament-cmake-pytest
      ros-jazzy-launch-testing-ament-cmake ros-jazzy-launch-testing-ros ros-jazzy-laser-geometry)

missing=()
for p in "${PKGS[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || missing+=("$p"); done
if [ ${#missing[@]} -eq 0 ]; then info "All required packages are installed."; exit 0; fi
info "Missing packages: ${missing[*]}"
[ $CHECK_ONLY -eq 1 ] && exit 1

if [ ! -f /opt/ros/jazzy/setup.bash ] && ! apt-cache policy ros-jazzy-ros-base 2>/dev/null | grep -q Candidate:.*[0-9]; then
  info "Adding the official ROS 2 apt repository (docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)"
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository -y universe
  ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F'"' '{print $4}')
  [ -n "$ver" ] || die "Could not determine ros-apt-source version (network?)"
  curl -fL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${UBUNTU_CODENAME:-$VERSION_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi
sudo apt-get update
sudo apt-get install -y "${missing[@]}"
info "Setup complete. Next: bash scripts/build_pc.sh"
