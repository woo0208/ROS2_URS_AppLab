# 외부 PC 스크립트들이 함께 쓰는 공통 함수 모음 (직접 실행하지 않고 다른 스크립트가 불러 씀).
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$REPO_DIR/pc/ros2_ws"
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
}

# ROS 2(DDS) 통신을 PC 내부로만 한정합니다. 센서 데이터는 WebSocket으로 이미 PC에 도착하므로
# DDS가 Wi-Fi를 쓸 필요가 없습니다 (이전 프로젝트에서 가장 까다로웠던 Wi-Fi DDS 설정 문제를 피함).
# 다른 컴퓨터에서도 토픽을 봐야 할 때만 RADAR_DDS_RANGE=SUBNET 으로 바꾸세요.
ros_local_only() {
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${RADAR_DDS_RANGE:-LOCALHOST}"
  unset ROS_LOCALHOST_ONLY || true
}
