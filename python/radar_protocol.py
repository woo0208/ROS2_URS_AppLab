"""Shared constants for the radar-ros2 App (mirrors sketch/radar_protocol.h).

Also defines the JSON network schema sent to the external PC. See docs/PROTOCOL.md.
"""

PROTOCOL_VERSION = 1          # MCU <-> Linux Bridge protocol
SCHEMA_NAME = "radar-ros2.scan"
SCHEMA_VERSION = 1            # Linux -> PC WebSocket JSON schema

# Bridge method names (MCU -> Linux notifications, Linux -> MCU call)
SAMPLE_METHOD = "radar_sample"
SCAN_DONE_METHOD = "radar_scan_done"
HEARTBEAT_METHOD = "radar_heartbeat"
GET_CONFIG_METHOD = "radar_get_config"

# Expected firmware geometry (the firmware's radar_get_config reply overrides it at runtime)
DEFAULT_GEOMETRY = {
    "start_deg": -75,
    "step_deg": 15,
    "count": 11,
    "min_range_mm": 20,
    "max_range_mm": 2000,
}

# SampleStatus codes from the MCU, plus MISSING assigned on Linux for slots never received.
STATUS_NAMES = {
    0: "",                 # valid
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

CONFIG_FIELDS = [
    "protocol_version", "start_deg", "step_deg", "count", "min_range_mm", "max_range_mm",
    "settle_ms", "return_ms", "ping_interval_ms", "echo_rise_timeout_us",
    "echo_width_timeout_us", "servo_ok", "trig_pin", "echo_pin", "servo_pin",
    "uptime_ms", "scans_completed",
]


def status_name(code):
    return STATUS_NAMES.get(int(code), f"unknown_status_{int(code)}")


def decode_config(values):
    """Turn the firmware's int array into a dict; raises ValueError on a malformed reply."""
    values = list(values)
    if len(values) < len(CONFIG_FIELDS):
        raise ValueError(f"radar_get_config returned {len(values)} fields, expected {len(CONFIG_FIELDS)}")
    cfg = {name: int(values[i]) for i, name in enumerate(CONFIG_FIELDS)}
    if cfg["protocol_version"] != PROTOCOL_VERSION:
        raise ValueError(f"firmware protocol {cfg['protocol_version']} != expected {PROTOCOL_VERSION}")
    return cfg
