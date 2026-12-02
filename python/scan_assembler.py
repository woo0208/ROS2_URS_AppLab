"""MCU가 한 칸씩 보내는 측정값을 모아 "스캔 1회분(11칸)" 메시지로 묶어 주는 부품.

여러 스레드에서 동시에 써도 안전합니다 (측정값은 Bridge 스레드에서, 시간 초과 검사는 App 루프에서 옴).
내보내는 스캔은 언제나 정확히 11칸이며, 끝내 도착하지 않은 칸은 실패 이유 "missing" 으로 채우고
스캔 전체에 complete=False (불완전) 표시를 붙입니다.
"""

import threading
import time

import radar_protocol as rp


class ScanAssembler:
    """낱개 측정값 -> 11칸 스캔 조립기.

    다음 상황을 스스로 처리합니다:
    - 순서가 뒤바뀌어 도착: 칸 번호(index) 자리에 넣으므로 문제없음
    - 같은 칸이 두 번 도착: 두 번째는 버림
    - "스캔 끝" 신호 유실: 다음 스캔 번호가 오거나 3초가 지나면 불완전 스캔으로 내보냄
    - MCU 재시작(번호가 1로 돌아감): 감지해서 기록하고, Linux 번호(scan_id)는 계속 증가시킴
    """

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

    # -- 설정 --------------------------------------------------------------------------
    def set_geometry(self, geometry):
        """펌웨어가 알려 준 실제 스캔 설정(시작 각, 간격, 칸 수 등)으로 바꿉니다."""
        with self._lock:
            self._geometry.update({k: int(v) for k, v in geometry.items() if k in rp.DEFAULT_GEOMETRY})

    @property
    def geometry(self):
        """현재 스캔 설정의 복사본."""
        with self._lock:
            return dict(self._geometry)

    # -- 입력 --------------------------------------------------------------------------
    def add_sample(self, mcu_scan_id, index, angle_deg, distance_mm, status, echo_us, offset_ms):
        """측정 1칸(radar_sample)을 받아 처리합니다. 이 때문에 완성된 스캔이 있으면 목록으로 돌려줍니다."""
        out = []
        with self._lock:
            mcu_scan_id, index, angle_deg = int(mcu_scan_id), int(index), int(angle_deg)
            self.stats["samples"] += 1
            if self._mcu_scan_id is None and mcu_scan_id == self._last_emitted_mcu_id:
                self.stats["late_samples"] += 1  # 이미 내보낸 스캔의 늦게 온 칸 -> 버림
                return out
            previous = self._mcu_scan_id if self._mcu_scan_id is not None else self._last_emitted_mcu_id
            if self._mcu_scan_id is not None and mcu_scan_id != self._mcu_scan_id:
                out.append(self._emit_locked(done_info=None))  # 새 스캔 번호가 왔다 = 이전 스캔의 끝 신호가 유실됨 -> 불완전으로 내보냄
            if previous is not None and mcu_scan_id < previous:
                self.stats["mcu_restarts"] += 1  # 번호가 줄었다 = MCU가 재시작해서 1부터 다시 셈
            if self._mcu_scan_id is None:
                self._mcu_scan_id = mcu_scan_id
                self._slots = {}
            # 칸 번호가 범위 밖이면 버리고, 이미 받은 칸이면 중복으로 버리고, 아니면 해당 자리에 저장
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
        """MCU의 "스캔 끝" 신호를 받으면, 지금 모으던 스캔을 완성해 내보냅니다."""
        out = []
        with self._lock:
            if self._mcu_scan_id is not None and int(mcu_scan_id) == self._mcu_scan_id:
                out.append(self._emit_locked(done_info={"sample_count": int(sample_count),
                                                        "sweep_ms": int(sweep_ms),
                                                        "period_ms": int(period_ms)}))
        self._dispatch(out)
        return out

    def check_timeout(self):
        """3초(partial_timeout_s) 동안 새 칸이 안 오면, 모으던 스캔을 불완전 상태로 내보냅니다."""
        out = []
        with self._lock:
            if self._mcu_scan_id is not None and self._last_sample_at is not None and \
                    self._clock() - self._last_sample_at > self._partial_timeout_s:
                out.append(self._emit_locked(done_info=None))
        self._dispatch(out)
        return out

    # -- 출력 --------------------------------------------------------------------------
    def _emit_locked(self, done_info):
        """모은 칸들로 11칸짜리 스캔 메시지를 만듭니다 (잠금을 잡은 상태에서 호출).

        빈 칸은 "missing", 실패한 칸은 거리 None(0이 아님)으로 채웁니다.
        "스캔 끝" 신호가 왔고 11칸이 모두 있을 때만 complete=True 입니다.
        """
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
        """완성된 스캔들을 on_scan 함수로 넘깁니다 (잠금을 푼 뒤에 호출해 멈춤을 방지)."""
        if self._on_scan:
            for scan in scans:
                self._on_scan(scan)
