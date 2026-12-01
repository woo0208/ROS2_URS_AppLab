# Shared helpers for the external-PC scripts (sourced, not executed).
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$REPO_DIR/pc/ros2_ws"
ROS_DISTRO_EXPECTED=jazzy

die() { echo "ERROR: $*" >&2; exit 1; }
info() { echo "[radar-pc] $*"; }

source_ros() {
  local setup="/opt/ros/$ROS_DISTRO_EXPECTED/setup.bash"
  [ -f "$setup" ] || die "ROS 2 Jazzy not found at $setup. Run: bash scripts/setup_pc.sh"
  # ROS setup scripts reference unset variables; relax nounset while sourcing.
  set +u; source "$setup"; set -u
}

source_ws() {
  source_ros
  [ -f "$WS_DIR/install/setup.bash" ] || die "Workspace not built. Run: bash scripts/build_pc.sh"
  set +u; source "$WS_DIR/install/setup.bash"; set -u
}

# Keep ROS 2 (DDS) traffic inside the PC: sensor data reaches the PC over the WebSocket stream,
# so DDS never needs Wi-Fi. Set RADAR_DDS_RANGE=SUBNET only if other machines must see the topics.
ros_local_only() {
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${RADAR_DDS_RANGE:-LOCALHOST}"
  unset ROS_LOCALHOST_ONLY || true
}
