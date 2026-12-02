"""radar-ros2 앱에서 공통으로 쓰는 상수 모음 (MCU 쪽 sketch/radar_protocol.h 와 같은 값).

외부 PC로 보내는 JSON 메시지의 이름·버전도 여기서 정합니다. 자세한 형식은 docs/PROTOCOL.md 참고.
"""

PROTOCOL_VERSION = 1          # MCU <-> Linux 내부 통신(Bridge) 약속 버전
SCHEMA_NAME = "radar-ros2.scan"
SCHEMA_VERSION = 1            # Linux -> PC 로 보내는 WebSocket JSON 형식 버전

# Bridge 메시지 이름 (MCU -> Linux 알림 3종, Linux -> MCU 설정 요청 1종)
SAMPLE_METHOD = "radar_sample"
SCAN_DONE_METHOD = "radar_scan_done"
HEARTBEAT_METHOD = "radar_heartbeat"
GET_CONFIG_METHOD = "radar_get_config"

# 기본 스캔 설정. 실행 중에는 펌웨어가 radar_get_config 로 알려 준 실제 값으로 덮어씁니다.
DEFAULT_GEOMETRY = {
    "start_deg": -75,
    "step_deg": 15,
    "count": 11,
    "min_range_mm": 20,
    "max_range_mm": 2000,
}

# MCU가 보내는 상태 코드 -> 이름. 7번(missing)은 끝내 도착하지 않은 칸에 Linux가 붙이는 값입니다.
STATUS_NAMES = {
    0: "",                 # 정상 (실패 이유 없음)
    1: "no_echo",
    2: "echo_timeout",
    3: "too_near",
    4: "too_far",
    5: "echo_stuck_high",
    6: "servo_fault",
    7: "missing",
}
STATUS_OK = 0
STATUS_MISSING = 7

# radar_get_config 가 돌려주는 정수 배열의 각 칸 이름 (MCU의 ConfigField 순서와 같아야 함)
CONFIG_FIELDS = [
    "protocol_version", "start_deg", "step_deg", "count", "min_range_mm", "max_range_mm",
    "settle_ms", "return_ms", "ping_interval_ms", "echo_rise_timeout_us",
    "echo_width_timeout_us", "servo_ok", "trig_pin", "echo_pin", "servo_pin",
    "uptime_ms", "scans_completed",
]


def status_name(code):
    """상태 코드 숫자를 사람이 읽는 이름으로 바꿉니다. 모르는 코드는 unknown_status_N."""
    return STATUS_NAMES.get(int(code), f"unknown_status_{int(code)}")


def decode_config(values):
    """펌웨어가 보낸 정수 배열을 {이름: 값} 사전으로 바꿉니다. 개수나 버전이 안 맞으면 ValueError."""
    values = list(values)
    if len(values) < len(CONFIG_FIELDS):
        raise ValueError(f"radar_get_config returned {len(values)} fields, expected {len(CONFIG_FIELDS)}")
    cfg = {name: int(values[i]) for i, name in enumerate(CONFIG_FIELDS)}
    if cfg["protocol_version"] != PROTOCOL_VERSION:
        raise ValueError(f"firmware protocol {cfg['protocol_version']} != expected {PROTOCOL_VERSION}")
    return cfg
