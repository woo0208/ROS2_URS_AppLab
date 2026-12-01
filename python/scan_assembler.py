"""Assembles per-sample Bridge notifications from the MCU into complete scan messages.

Thread-safe: samples arrive on the Bridge handler thread, timeouts are checked from the
App loop. Every emitted scan always has exactly `count` slots; slots that never arrived are
marked invalid with failure_reason "missing" and the scan is flagged complete=False.
"""

import threading
import time

import radar_protocol as rp


class ScanAssembler:
    def __init__(self, geometry=None, session_id="", on_scan=None, partial_timeout_s=3.0,
                 clock=time.monotonic, wall_clock=time.time):
        self._lock = threading.Lock()
        self._geometry = dict(geometry or rp.DEFAULT_GEOMETRY)
        self._session_id = session_id
        self._on_scan = on_scan
        self._partial_timeout_s = partial_timeout_s
        self._clock = clock
        self._wall_clock = wall_clock
        self._mcu_scan_id = None
        self._slots = {}
        self._last_sample_at = None
        self._scan_seq = 0
        self._last_emitted_mcu_id = None
        self.stats = {
            "samples": 0, "duplicate_samples": 0, "bad_index_samples": 0, "angle_mismatch_samples": 0,
            "scans_complete": 0, "scans_incomplete": 0, "late_samples": 0, "mcu_restarts": 0,
        }

    # -- configuration -----------------------------------------------------------------
    def set_geometry(self, geometry):
        with self._lock:
            self._geometry.update({k: int(v) for k, v in geometry.items() if k in rp.DEFAULT_GEOMETRY})

    @property
    def geometry(self):
        with self._lock:
            return dict(self._geometry)

    # -- input -------------------------------------------------------------------------
    def add_sample(self, mcu_scan_id, index, angle_deg, distance_mm, status, echo_us, offset_ms):
        """Handle one radar_sample notification. Returns the list of scans emitted."""
        out = []
        with self._lock:
            mcu_scan_id, index, angle_deg = int(mcu_scan_id), int(index), int(angle_deg)
            self.stats["samples"] += 1
            if self._mcu_scan_id is None and mcu_scan_id == self._last_emitted_mcu_id:
                self.stats["late_samples"] += 1  # that scan was already flushed; drop the straggler
                return out
            previous = self._mcu_scan_id if self._mcu_scan_id is not None else self._last_emitted_mcu_id
            if self._mcu_scan_id is not None and mcu_scan_id != self._mcu_scan_id:
                out.append(self._emit_locked(done_info=None))  # scan_done was lost
            if previous is not None and mcu_scan_id < previous:
                self.stats["mcu_restarts"] += 1  # MCU scan ids restart at 1 after a reset
            if self._mcu_scan_id is None:
                self._mcu_scan_id = mcu_scan_id
                self._slots = {}
            count = self._geometry["count"]
            if not 0 <= index < count:
                self.stats["bad_index_samples"] += 1
            elif index in self._slots:
                self.stats["duplicate_samples"] += 1
            else:
                expected = self._geometry["start_deg"] + index * self._geometry["step_deg"]
                if angle_deg != expected:
                    self.stats["angle_mismatch_samples"] += 1
                self._slots[index] = {
                    "sample_index": index,
                    "angle_deg": angle_deg,
                    "status_code": int(status),
                    "distance_mm": int(distance_mm),
                    "echo_us": int(echo_us),
                    "offset_ms": int(offset_ms),
                }
            self._last_sample_at = self._clock()
        self._dispatch(out)
        return out

    def scan_done(self, mcu_scan_id, sample_count, sweep_ms, period_ms):
        out = []
        with self._lock:
            if self._mcu_scan_id is not None and int(mcu_scan_id) == self._mcu_scan_id:
                out.append(self._emit_locked(done_info={"sample_count": int(sample_count),
                                                        "sweep_ms": int(sweep_ms),
                                                        "period_ms": int(period_ms)}))
        self._dispatch(out)
        return out

    def check_timeout(self):
        """Flush a partial scan if no sample arrived for partial_timeout_s."""
        out = []
        with self._lock:
            if self._mcu_scan_id is not None and self._last_sample_at is not None and \
                    self._clock() - self._last_sample_at > self._partial_timeout_s:
                out.append(self._emit_locked(done_info=None))
        self._dispatch(out)
        return out

    # -- output ------------------------------------------------------------------------
    def _emit_locked(self, done_info):
        g = self._geometry
        samples = []
        for i in range(g["count"]):
            raw = self._slots.get(i)
            expected_angle = g["start_deg"] + i * g["step_deg"]
            if raw is None:
                samples.append({"sample_index": i, "angle_deg": expected_angle, "distance_mm": None,
                                "valid": False, "failure_reason": "missing",
                                "status_code": rp.STATUS_MISSING, "echo_us": None, "offset_ms": None})
                continue
            valid = raw["status_code"] == rp.STATUS_OK
            samples.append({
                "sample_index": i,
                "angle_deg": raw["angle_deg"],
                "distance_mm": raw["distance_mm"] if valid else None,
                "valid": valid,
                "failure_reason": rp.status_name(raw["status_code"]),
                "status_code": raw["status_code"],
                "echo_us": raw["echo_us"],
                "offset_ms": raw["offset_ms"],
            })
        complete = done_info is not None and len(self._slots) == g["count"]
        self._scan_seq += 1
        self.stats["scans_complete" if complete else "scans_incomplete"] += 1
        msg = {
            "type": "scan",
            "schema": rp.SCHEMA_NAME,
            "schema_version": rp.SCHEMA_VERSION,
            "session_id": self._session_id,
            "scan_id": self._scan_seq,
            "mcu_scan_id": self._mcu_scan_id,
            "complete": complete,
            "linux_time": round(self._wall_clock(), 6),
            "sweep_ms": done_info["sweep_ms"] if done_info else None,
            "period_ms": (done_info["period_ms"] or None) if done_info else None,
            "geometry": dict(g),
            "sample_count": g["count"],
            "valid_count": sum(1 for s in samples if s["valid"]),
            "samples": samples,
        }
        self._last_emitted_mcu_id = self._mcu_scan_id
        self._mcu_scan_id = None
        self._slots = {}
        self._last_sample_at = None
        return msg

    def _dispatch(self, scans):
        if self._on_scan:
            for scan in scans:
                self._on_scan(scan)
