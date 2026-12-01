"""Synthetic scans in the exact production schema (same fields as python/scan_assembler.py).

Each scenario is a function k -> list of 11 (distance_mm | None, failure_reason) tuples for scan
number k (0-based). `build_scan_message` wraps them into a schema-v1 message, and
`apply_fault` mutates a message to exercise the receiver's validation paths.
"""

import copy
import math
import random
import time

START_DEG, STEP_DEG, COUNT = -75, 15, 11
GEOMETRY = {"start_deg": START_DEG, "step_deg": STEP_DEG, "count": COUNT, "min_range_mm": 20, "max_range_mm": 2000}

STATUS_CODES = {"": 0, "no_echo": 1, "echo_timeout": 2, "too_near": 3, "too_far": 4, "echo_stuck_high": 5,
                "servo_fault": 6, "missing": 7}


def _ok(mm):
    return (int(mm), "")


def _flat(mm):
    return [_ok(mm) for _ in range(COUNT)]


def scenario_safe(k):
    return _flat(1500)


def scenario_all_valid(k):
    return [_ok(900 + 60 * i) for i in range(COUNT)]


def scenario_warning(k):
    s = _flat(1600)
    s[5] = _ok(800)
    return s


def scenario_danger(k):
    s = _flat(1600)
    s[6] = _ok(350)
    return s


def scenario_normal(k):
    base = [1700, 1450, 1200, 1100, 950, 820, 900, 1300, 1600, 1800, 1900]
    return [_ok(v) for v in base]


def scenario_some_invalid(k):
    s = scenario_normal(k)
    s[0] = (None, "echo_timeout")
    s[3] = (None, "no_echo")
    s[9] = (None, "too_near")
    return s


def scenario_all_invalid(k):
    return [(None, "no_echo") for _ in range(COUNT)]


def scenario_unknown(k):
    return [(None, "echo_timeout") for _ in range(COUNT)]


def scenario_approaching(k):
    s = _flat(1800)
    # straight ahead, 12 cm closer every scan, then the target jumps back (repeats every 14 scans)
    s[5] = _ok(max(300, 1600 - 120 * (k % 14)))
    return s


def scenario_stationary(k):
    s = _flat(1800)
    s[5] = _ok(900)
    return s


def scenario_noise(k):
    rng = random.Random(1000 + k)
    s = [_ok(1200 + rng.randint(-20, 20)) for _ in range(COUNT)]
    if k % 7 == 3:
        s[4] = _ok(700)  # isolated one-scan spike
    return s


def scenario_hysteresis(k):
    seq = [600, 480, 520, 540, 560, 1020, 1040, 1060]
    s = _flat(1800)
    s[5] = _ok(seq[k % len(seq)])
    return s


def scenario_demo(k):
    """Presentation loop (~40 scans): safe -> target approaches -> danger -> leaves -> invalid."""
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


FAULTS = ("wrong_count", "out_of_order", "duplicate", "incomplete", "angle_mismatch")


def apply_fault(msg, fault, previous=None):
    """Return a list of messages to send instead of `msg` for the given fault."""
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
    return {"type": "hello", "schema": "radar-ros2.scan", "schema_version": 1, "session_id": session_id,
            "server": "radar-ros2 MOCK (no UNO Q)", "geometry": dict(GEOMETRY), "firmware_config": None,
            "linux_time": round(time.time(), 6)}


def heartbeat_message(session_id, scans_sent, last_scan_id):
    return {"type": "heartbeat", "schema_version": 1, "session_id": session_id, "linux_time": round(time.time(), 6),
            "mcu_alive": True, "servo_ok": True, "scans_sent": scans_sent, "last_scan_id": last_scan_id,
            "clients": 1, "mock": True}


def degrees(index):
    return START_DEG + index * STEP_DEG


def radians(index):
    return math.radians(degrees(index))
