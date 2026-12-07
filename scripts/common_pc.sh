# 외부 PC 스크립트들이 함께 쓰는 공통 함수 모음 (직접 실행하지 않고 다른 스크립트가 불러 씀).
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$REPO_DIR/pc/ros2_ws"
# The board-side package (ultrasonic_radar: radar_node + mcu_sim) is built on the PC too, for
# --mock / --replay and the tests. It is the same source the UNO Q's Docker image builds.
BOARD_SRC="$REPO_DIR/board/ros2_ws/src"
ROS_DISTRO_EXPECTED=jazzy

# 오류 메시지를 출력하고 종료 / 진행 상황 메시지 출력
die() { echo "ERROR: $*" >&2; exit 1; }
info() { echo "[radar-pc] $*"; }

# ROS 2 Jazzy 환경 불러오기 (없으면 설치 방법 안내 후 종료)
source_ros() {
  local setup="/opt/ros/$ROS_DISTRO_EXPECTED/setup.bash"
  [ -f "$setup" ] || die "ROS 2 Jazzy not found at $setup. Run: bash scripts/setup_pc.sh"
  # ROS 환경 설정 스크립트는 정의 안 된 변수를 참조하므로, 불러오는 동안만 해당 검사를 잠시 끔
  set +u; source "$setup"; set -u
}

# 우리가 빌드한 패키지 환경 불러오기 (빌드 안 했으면 안내 후 종료)
source_ws() {
  source_ros
  [ -f "$WS_DIR/install/setup.bash" ] || die "Workspace not built. Run: bash scripts/build_pc.sh"
  set +u; source "$WS_DIR/install/setup.bash"; set -u
  [ -x "$WS_DIR/install/ultrasonic_radar/lib/ultrasonic_radar/radar_node" ] ||
    die "Board package missing from the workspace (built before the DDS-only change?). Run: bash scripts/build_pc.sh --clean"
}

# colcon in pc/ros2_ws over both source trees: pc/ros2_ws/src (radar_ros2_pc) + board/ros2_ws/src.
colcon_pc() {
  command -v colcon >/dev/null || die "colcon missing. Run: bash scripts/setup_pc.sh"
  [ -f /usr/include/msgpack.hpp ] || die "msgpack-cxx headers missing (libmsgpack-cxx-dev). Run: bash scripts/setup_pc.sh"
  (cd "$WS_DIR" && colcon "$@")
}
COLCON_PATHS=(--base-paths "$WS_DIR/src" "$BOARD_SRC")

# mock / replay: the simulated board runs on this PC, so DDS stays inside it. Simulated data never
# reaches the LAN and never mixes with a real UNO Q on the same domain.
ros_local_only() {
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export ROS_STATIC_PEERS=
  unset ROS_LOCALHOST_ONLY || true
}

# Live board: /scan comes from the UNO Q's radar_node over Wi-Fi, so discovery must reach the subnet.
# Same defaults as board/docker-compose.yml (PROJECT01): domain 0, Fast DDS, SUBNET.
ros_dds_subnet() {
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  export ROS_STATIC_PEERS="${ROS_STATIC_PEERS:-}"
  unset ROS_LOCALHOST_ONLY || true
}

# Read-only check: under WSL2's default NAT networking the board cannot reach this Linux, so DDS
# from the UNO Q will not arrive. Prints what to change; never changes anything itself.
warn_if_wsl_nat() {
  grep -qi microsoft /proc/version 2>/dev/null || return 0
  local lan
  # Ignore lo (WSL puts its DNS tunnel address 10.255.255.254 there) and the NAT range 172.16/12.
  lan=$(ip -4 -o addr show scope global 2>/dev/null | awk '$2 != "lo" {print $4}' |
        grep -Ev '^(172\.(1[6-9]|2[0-9]|3[01])\.)' | head -n1 || true)
  if [ -z "$lan" ]; then
    cat >&2 <<'MSG'
WARNING: WSL2 runs in NAT mode (no LAN address in this Linux). DDS packets from the UNO Q cannot reach it.
  1. In Windows, add to %UserProfile%\.wslconfig:   [wsl2]   networkingMode=mirrored
  2. PowerShell: wsl --shutdown, then reopen this terminal (needs Windows 11 22H2 or newer).
  3. Allow inbound UDP for DDS (Windows / Hyper-V firewall), or use a Private network profile.
  If multicast is filtered on the Wi-Fi, also pass --peer <UNO-Q-IP> (ROS_STATIC_PEERS).
MSG
  else
    info "WSL2 has a LAN address ($lan): mirrored networking looks active"
  fi
}
