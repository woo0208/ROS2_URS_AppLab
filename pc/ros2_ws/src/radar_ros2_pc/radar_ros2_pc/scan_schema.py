"""보드에서 받은 WebSocket 스캔 메시지(형식 v1)를 검사하고 ROS용 값으로 바꾸는 부품.

ROS를 전혀 쓰지 않는 순수 Python이라 어디서든 단위 시험할 수 있습니다.
메시지 형식은 docs/PROTOCOL.md 에 정리돼 있고, 보드에서는 python/scan_assembler.py 가 만듭니다.
잘못된 데이터가 분석·화면에 섞이지 않도록, 이상한 메시지는 이유와 함께 거부합니다.
"""

import math

SCHEMA_NAME = "radar-ros2.scan"
SCHEMA_VERSION = 1

# 실패 이유 -> LaserScan 거리값 표현 (ROS 표준 REP 117):
#   +inf: 범위 안에 반사되는 물체 없음, -inf: 최소 거리보다 가까움, NaN: 쓸 수 있는 측정값 없음.
POS_INF_REASONS = {"echo_timeout", "too_far"}
NEG_INF_REASONS = {"too_near"}

# 스캔 메시지와 각 칸에 반드시 있어야 하는 항목
REQUIRED_SCAN_FIELDS = ("scan_id", "session_id", "sample_count", "geometry", "samples")
REQUIRED_SAMPLE_FIELDS = ("sample_index", "angle_deg", "distance_mm", "valid", "failure_reason")


class ScanRejected(ValueError):
    """발행하면 안 되는 메시지일 때 발생하는 오류. reason 은 짧은 이유 이름 (예: sample_count)."""

    def __init__(self, reason, detail):
        super().__init__(f"{reason}: {detail}")
        self.reason = reason
        self.detail = detail


class ScanValidator:
    """스캔 검사기. 세션마다 마지막으로 받은 스캔 번호를 기억해서 중복·과거 스캔을 걸러 냅니다."""

    def __init__(self, expected_count=11, angle_tolerance_deg=0.5, range_min_m=0.02, range_max_m=2.0):
        self.expected_count = expected_count
        self.angle_tolerance_deg = angle_tolerance_deg
        self.range_min_m = range_min_m
        self.range_max_m = range_max_m
        self._last = {}  # 세션 이름 -> 마지막으로 받아들인 스캔 번호

    def reset_session(self):
        """기억한 스캔 번호를 모두 지웁니다."""
        self._last.clear()

    def validate(self, msg):
        """스캔 1회를 검사합니다. 통과하면 정리된 사전을 돌려주고, 아니면 ScanRejected 를 발생시킵니다.

        검사 순서: 형식·버전 -> 필수 항목 -> 칸 수(11) -> 칸 번호·중복·각도 -> 스캔 번호 중복
        -> 칸별 거리를 m 단위로 바꾸고 무효 칸은 inf/NaN 으로 표시
        """
        if not isinstance(msg, dict) or msg.get("type") != "scan":
            raise ScanRejected("not_a_scan", "message type is not 'scan'")
        if msg.get("schema_version") != SCHEMA_VERSION:
            raise ScanRejected("schema_version", f"got {msg.get('schema_version')!r}, expected {SCHEMA_VERSION}")
        for key in REQUIRED_SCAN_FIELDS:
            if key not in msg:
                raise ScanRejected("missing_field", key)
        geometry = msg["geometry"]
        try:
            start = float(geometry["start_deg"])
            step = float(geometry["step_deg"])
            count = int(geometry["count"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ScanRejected("bad_geometry", str(exc)) from None
        samples = msg["samples"]
        if not isinstance(samples, list):
            raise ScanRejected("bad_samples", "samples is not a list")
        if count != self.expected_count or msg["sample_count"] != self.expected_count or \
                len(samples) != self.expected_count:
            raise ScanRejected("sample_count", f"geometry.count={count} sample_count={msg['sample_count']} "
                                               f"len(samples)={len(samples)}, expected {self.expected_count}")
        if step <= 0:
            raise ScanRejected("bad_geometry", f"step_deg={step}")

        # 칸을 번호 순으로 정리하면서 번호 범위·중복·각도(허용 오차 0.5도)를 확인
        by_index = {}
        for s in samples:
            if not isinstance(s, dict) or any(k not in s for k in REQUIRED_SAMPLE_FIELDS):
                raise ScanRejected("bad_sample", f"sample missing fields: {s!r}")
            idx = s["sample_index"]
            if not isinstance(idx, int) or not 0 <= idx < count:
                raise ScanRejected("bad_index", f"sample_index={idx!r}")
            if idx in by_index:
                raise ScanRejected("duplicate_index", f"sample_index {idx} appears twice")
            expected_angle = start + idx * step
            if abs(float(s["angle_deg"]) - expected_angle) > self.angle_tolerance_deg:
                raise ScanRejected("angle_mismatch", f"sample {idx}: angle {s['angle_deg']} deg, "
                                                     f"expected {expected_angle:g} deg")
            by_index[idx] = s
        ordered = [by_index[i] for i in range(count)]
        was_ordered = [s["sample_index"] for s in samples] == list(range(count))

        # 같은 세션에서 이미 받은 번호 이하면 중복/과거 스캔으로 거부
        session = str(msg["session_id"])
        scan_id = msg["scan_id"]
        if not isinstance(scan_id, int):
            raise ScanRejected("bad_scan_id", f"scan_id={scan_id!r}")
        last = self._last.get(session)
        if last is not None and scan_id <= last:
            raise ScanRejected("duplicate_scan_id", f"scan_id {scan_id} <= last accepted {last} (session {session})")

        # 칸별 거리 변환: 유효하면 mm -> m. "유효"라고 와도 범위(0.02~2.0 m) 밖이면 무효로 바꿈
        ranges, reasons, distances, echo = [], [], [], []
        for s in ordered:
            reason = s.get("failure_reason") or ""
            d = s.get("distance_mm")
            valid = bool(s.get("valid")) and isinstance(d, (int, float)) and not isinstance(d, bool)
            if valid:
                r = float(d) / 1000.0
                if not self.range_min_m <= r <= self.range_max_m:
                    valid = False
                    reason = "too_near" if r < self.range_min_m else "too_far"
            if valid:
                ranges.append(r)
                reasons.append("")
                distances.append(int(round(float(d))))
            else:
                if not reason:
                    reason = "invalid"
                if reason in POS_INF_REASONS:
                    ranges.append(math.inf)
                elif reason in NEG_INF_REASONS:
                    ranges.append(-math.inf)
                else:
                    ranges.append(math.nan)
                reasons.append(reason)
                distances.append(None)
            echo.append(s.get("echo_us"))

        # 칸 사이 측정 시간 간격(중앙값)과 스캔 주기를 LaserScan 시간 정보로 사용
        offsets = [s.get("offset_ms") for s in ordered]
        steps = [b - a for a, b in zip(offsets, offsets[1:]) if isinstance(a, int) and isinstance(b, int)]
        time_increment = (sorted(steps)[len(steps) // 2] / 1000.0) if steps else 0.0
        period_ms = msg.get("period_ms")

        self._last[session] = scan_id
        return {
            "scan_id": scan_id,
            "session_id": session,
            "mcu_scan_id": msg.get("mcu_scan_id"),
            "complete": bool(msg.get("complete", False)),
            "was_ordered": was_ordered,
            "angle_min_rad": math.radians(start),
            "angle_increment_rad": math.radians(step),
            "angle_max_rad": math.radians(start + (count - 1) * step),
            "ranges": ranges,
            "failure_reasons": reasons,
            "distances_mm": distances,
            "echo_us": echo,
            "valid_count": sum(1 for r in reasons if not r),
            "time_increment_s": max(0.0, time_increment),
            "scan_time_s": (period_ms / 1000.0) if isinstance(period_ms, (int, float)) and period_ms > 0 else 0.0,
            "linux_time": msg.get("linux_time"),
            "sweep_ms": msg.get("sweep_ms"),
            "period_ms": period_ms,
        }
