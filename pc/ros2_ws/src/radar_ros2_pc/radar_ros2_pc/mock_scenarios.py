"""가상 보드가 보낼 가짜 스캔 데이터 모음 (실제 보드의 python/scan_assembler.py 와 항목이 똑같음).

각 시나리오는 "k번째 스캔(0부터)"을 받아 11칸의 (거리 mm 또는 None, 실패 이유) 목록을 돌려주는 함수입니다.
build_scan_message 는 이것을 실제와 같은 형식(v1)의 메시지로 포장하고,
apply_fault 는 일부러 메시지를 망가뜨려 수신기의 검사 기능이 제대로 걸러 내는지 시험합니다.
"""

import copy
import math
import random
import time

# 실제 펌웨어와 같은 스캔 설정: -75도부터 15도 간격 11칸
START_DEG, STEP_DEG, COUNT = -75, 15, 11
GEOMETRY = {"start_deg": START_DEG, "step_deg": STEP_DEG, "count": COUNT, "min_range_mm": 20, "max_range_mm": 2000}

# 실패 이유 이름 -> 상태 코드 (MCU 펌웨어와 같은 번호)
STATUS_CODES = {"": 0, "no_echo": 1, "echo_timeout": 2, "too_near": 3, "too_far": 4, "echo_stuck_high": 5,
                "servo_fault": 6, "missing": 7}


# 정상 측정 1칸
def _ok(mm):
    return (int(mm), "")


# 11칸 모두 같은 거리
def _flat(mm):
    return [_ok(mm) for _ in range(COUNT)]


# --- 시나리오들 (k = 몇 번째 스캔인지) ---

# 모든 방향 1.5 m: SAFE
def scenario_safe(k):
    return _flat(1500)


# 모든 칸 유효, 방향마다 거리가 조금씩 다름
def scenario_all_valid(k):
    return [_ok(900 + 60 * i) for i in range(COUNT)]


# 정면에만 0.8 m 물체: WARNING
def scenario_warning(k):
    s = _flat(1600)
    s[5] = _ok(800)
    return s


# +15도 방향에 0.35 m 물체: DANGER
def scenario_danger(k):
    s = _flat(1600)
    s[6] = _ok(350)
    return s


# 평범한 방 안 모습 같은 거리 분포
def scenario_normal(k):
    base = [1700, 1450, 1200, 1100, 950, 820, 900, 1300, 1600, 1800, 1900]
    return [_ok(v) for v in base]


# 일부 칸만 측정 실패 (여러 가지 실패 이유 섞음)
def scenario_some_invalid(k):
    s = scenario_normal(k)
    s[0] = (None, "echo_timeout")
    s[3] = (None, "no_echo")
    s[9] = (None, "too_near")
    return s


# 모든 칸 no_echo (센서 전원이 빠진 상황): UNKNOWN
def scenario_all_invalid(k):
    return [(None, "no_echo") for _ in range(COUNT)]


# 모든 칸 echo_timeout (빈 공간): UNKNOWN
def scenario_unknown(k):
    return [(None, "echo_timeout") for _ in range(COUNT)]


# 정면 물체가 스캔마다 다가옴: APPROACHING
def scenario_approaching(k):
    s = _flat(1800)
    # 정면 물체가 스캔마다 12 cm씩 다가오다가 다시 멀리 돌아감 (14 스캔마다 반복)
    s[5] = _ok(max(300, 1600 - 120 * (k % 14)))
    return s


# 정면 0.9 m 물체가 가만히 있음: NOT_APPROACHING
def scenario_stationary(k):
    s = _flat(1800)
    s[5] = _ok(900)
    return s


# 약 1.2 m에서 ±2 cm 잡음 + 7 스캔마다 한 번 튀는 값: 접근으로 오판하지 않아야 함
def scenario_noise(k):
    rng = random.Random(1000 + k)
    s = [_ok(1200 + rng.randint(-20, 20)) for _ in range(COUNT)]
    if k % 7 == 3:
        s[4] = _ok(700)  # 한 번만 튀는 값
    return s


# 경계(0.5 m / 1.0 m) 근처를 오가는 거리: 상태가 깜빡이지 않는지 확인
def scenario_hysteresis(k):
    seq = [600, 480, 520, 540, 560, 1020, 1040, 1060]
    s = _flat(1800)
    s[5] = _ok(seq[k % len(seq)])
    return s


def scenario_demo(k):
    """발표 시연용 반복 (약 40 스캔): 안전 -> 물체 접근 -> 위험 -> 멀어짐 -> 일부 측정 실패."""
    phase = k % 40
    s = _flat(1800)
    s[0] = (None, "echo_timeout")
    if phase < 6:
        s[7] = _ok(1500)
    elif phase < 18:
        s[5] = _ok(max(350, 1700 - 110 * (phase - 6)))
    elif phase < 24:
        s[5] = _ok(350)
    elif phase < 32:
        s[5] = _ok(min(1800, 350 + 180 * (phase - 24)))
    else:
        s = [(None, "echo_timeout") if i % 2 else _ok(1700) for i in range(COUNT)]
    return s


# 시나리오 이름 -> 함수 (--scenario 옵션에서 고름)
SCENARIOS = {
    "demo": scenario_demo,
    "normal": scenario_normal,
    "all_valid": scenario_all_valid,
    "some_invalid": scenario_some_invalid,
    "all_invalid": scenario_all_invalid,
    "unknown": scenario_unknown,
    "safe": scenario_safe,
    "warning": scenario_warning,
    "danger": scenario_danger,
    "approaching": scenario_approaching,
    "stationary": scenario_stationary,
    "noise": scenario_noise,
    "hysteresis": scenario_hysteresis,
}


def build_scan_message(scan_id, samples, session_id="mock-session", complete=True, period_ms=1300,
                       sweep_ms=1310, wall_time=None):
    """11칸 데이터를 실제 보드와 같은 형식의 scan 메시지로 포장합니다 (에코 시간도 거리에서 역산)."""
    out = []
    for i, (mm, reason) in enumerate(samples):
        valid = mm is not None and reason == ""
        code = STATUS_CODES.get(reason, 7)
        echo = int(round(mm * 2000 / 343)) if mm is not None else (15000 if reason == "echo_timeout" else 0)
        out.append({
            "sample_index": i,
            "angle_deg": START_DEG + i * STEP_DEG,
            "distance_mm": int(mm) if valid else None,
            "valid": valid,
            "failure_reason": "" if valid else (reason or "missing"),
            "status_code": 0 if valid else code,
            "echo_us": None if reason == "missing" else echo,
            "offset_ms": None if reason == "missing" else i * 86,
        })
    return {
        "type": "scan",
        "schema": "radar-ros2.scan",
        "schema_version": 1,
        "session_id": session_id,
        "scan_id": scan_id,
        "mcu_scan_id": scan_id,
        "complete": complete,
        "linux_time": round(time.time() if wall_time is None else wall_time, 6),
        "sweep_ms": sweep_ms if complete else None,
        "period_ms": period_ms if complete else None,
        "geometry": dict(GEOMETRY),
        "sample_count": COUNT,
        "valid_count": sum(1 for s in out if s["valid"]),
        "samples": out,
    }


# 주입할 수 있는 고장 종류: 칸 개수 오류, 순서 뒤섞기, 중복 전송, 불완전 스캔, 각도 어긋남
FAULTS = ("wrong_count", "out_of_order", "duplicate", "incomplete", "angle_mismatch")


def apply_fault(msg, fault, previous=None):
    """지정한 고장을 흉내 낸 메시지 목록을 돌려줍니다 (원래 msg 대신 보냄)."""
    m = copy.deepcopy(msg)
    if fault == "wrong_count":
        m["samples"] = m["samples"][:10]
        m["sample_count"] = 10
        return [m]
    if fault == "out_of_order":
        m["samples"] = list(reversed(m["samples"]))
        return [m]
    if fault == "duplicate":
        return [m, copy.deepcopy(m)]
    if fault == "incomplete":
        for s in m["samples"][7:]:
            s.update({"distance_mm": None, "valid": False, "failure_reason": "missing", "status_code": 7,
                      "echo_us": None, "offset_ms": None})
        m["complete"] = False
        m["sweep_ms"] = m["period_ms"] = None
        m["valid_count"] = sum(1 for s in m["samples"] if s["valid"])
        return [m]
    if fault == "angle_mismatch":
        m["samples"][4]["angle_deg"] += 7
        return [m]
    raise ValueError(f"unknown fault {fault!r}")


def hello_message(session_id="mock-session"):
    """접속 인사 메시지 (가상 보드임을 server 이름에 표시)."""
    return {"type": "hello", "schema": "radar-ros2.scan", "schema_version": 1, "session_id": session_id,
            "server": "radar-ros2 MOCK (no UNO Q)", "geometry": dict(GEOMETRY), "firmware_config": None,
            "linux_time": round(time.time(), 6)}


def heartbeat_message(session_id, scans_sent, last_scan_id):
    """1초마다 보내는 "살아 있음" 메시지."""
    return {"type": "heartbeat", "schema_version": 1, "session_id": session_id, "linux_time": round(time.time(), 6),
            "mcu_alive": True, "servo_ok": True, "scans_sent": scans_sent, "last_scan_id": last_scan_id,
            "clients": 1, "mock": True}


def degrees(index):
    """칸 번호 -> 각도(도)."""
    return START_DEG + index * STEP_DEG


def radians(index):
    """칸 번호 -> 각도(라디안)."""
    return math.radians(degrees(index))
