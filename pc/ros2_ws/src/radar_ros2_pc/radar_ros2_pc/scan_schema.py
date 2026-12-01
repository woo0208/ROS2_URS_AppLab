"""Validation and conversion of radar-ros2 WebSocket scan messages (schema v1).

Pure Python (no ROS imports) so it can be unit-tested anywhere. The schema is documented in
docs/PROTOCOL.md and produced on the UNO Q by python/scan_assembler.py.
"""

import math

SCHEMA_NAME = "radar-ros2.scan"
SCHEMA_VERSION = 1

# failure_reason -> LaserScan range encoding (REP 117):
#   +inf: nothing reflected within range, -inf: closer than range_min, NaN: no usable measurement.
POS_INF_REASONS = {"echo_timeout", "too_far"}
NEG_INF_REASONS = {"too_near"}

REQUIRED_SCAN_FIELDS = ("scan_id", "session_id", "sample_count", "geometry", "samples")
REQUIRED_SAMPLE_FIELDS = ("sample_index", "angle_deg", "distance_mm", "valid", "failure_reason")


class ScanRejected(ValueError):
    """Raised for a message that must not be published. `reason` is a short machine key."""

    def __init__(self, reason, detail):
        super().__init__(f"{reason}: {detail}")
        self.reason = reason
        self.detail = detail


class ScanValidator:
    """Validates scans and remembers the last accepted id per session (duplicate detection)."""

    def __init__(self, expected_count=11, angle_tolerance_deg=0.5, range_min_m=0.02, range_max_m=2.0):
        self.expected_count = expected_count
        self.angle_tolerance_deg = angle_tolerance_deg
        self.range_min_m = range_min_m
        self.range_max_m = range_max_m
        self._last = {}  # session_id -> last accepted scan_id

    def reset_session(self):
        self._last.clear()

    def validate(self, msg):
        """Return a normalized scan dict or raise ScanRejected."""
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

        session = str(msg["session_id"])
        scan_id = msg["scan_id"]
        if not isinstance(scan_id, int):
            raise ScanRejected("bad_scan_id", f"scan_id={scan_id!r}")
        last = self._last.get(session)
        if last is not None and scan_id <= last:
            raise ScanRejected("duplicate_scan_id", f"scan_id {scan_id} <= last accepted {last} (session {session})")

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
