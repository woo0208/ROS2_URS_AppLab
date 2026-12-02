"""radar-ros2 앱의 시작 파일 (UNO Q 보드의 Linux 쪽에서 실행).

데이터 흐름: MCU 펌웨어 --Bridge.notify--> ScanAssembler(11칸으로 묶기) --> StreamServer(WebSocket JSON)
--> 외부 PC의 ROS 2 수신 노드.
MCU는 스스로 스캔하고, 이 프로그램은 "전달"만 합니다. 그래서 PC 연결이 끊겨도 센서는 멈추지 않습니다.
로그는 `arduino-app-cli app logs` 로 볼 수 있습니다.
"""

import logging
import os
import threading
import time

from arduino.app_utils import App, Bridge, Logger

import radar_protocol as rp
from scan_assembler import ScanAssembler
from stream_server import StreamServer

log = Logger("radar")
_stream_log = logging.getLogger("radar.stream")
_stream_log.handlers = log.handlers
_stream_log.setLevel(logging.INFO)
_stream_log.propagate = False

# WebSocket 포트 (기본 8765, 환경 변수 RADAR_STREAM_PORT 로 변경 가능)
STREAM_PORT = int(os.environ.get("RADAR_STREAM_PORT", "8765"))
MCU_SILENCE_WARN_S = 5.0   # MCU에서 5초 넘게 아무 메시지도 없으면 경고
STATS_PERIOD_S = 30.0      # 30초마다 통계 로그 1줄

# 앱을 시작할 때마다 바뀌는 세션 이름 (시작 시각 + 프로세스 번호). PC가 "앱이 재시작됐다"를 알 수 있게 함
SESSION_ID = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()) + f"-{os.getpid()}"

# 앱 전체 상태 (여러 스레드가 함께 쓰므로 state_lock 으로 보호)
state = {
    "firmware_config": None,
    "mcu_last_seen": None,       # MCU에서 마지막으로 메시지를 받은 시각
    "mcu_uptime_ms": None,
    "mcu_scans_completed": None,
    "servo_ok": None,
    "scans_sent": 0,
    "last_scan_id": None,
    "last_valid_count": None,
    "failure_counts": {},
    "mcu_silent_logged": False,
}
state_lock = threading.Lock()


def hello_message():
    """PC가 처음 접속했을 때 보내는 인사 메시지 (스캔 설정, 펌웨어 정보 포함)."""
    with state_lock:
        cfg = state["firmware_config"]
    return {
        "type": "hello",
        "schema": rp.SCHEMA_NAME,
        "schema_version": rp.SCHEMA_VERSION,
        "session_id": SESSION_ID,
        "server": "radar-ros2 (Arduino UNO Q)",
        "geometry": assembler.geometry,
        "firmware_config": cfg,
        "linux_time": round(time.time(), 6),
    }


def status_snapshot():
    """지금 상태를 사전으로 정리합니다. 1초 heartbeat와 /health 응답에 쓰입니다."""
    with state_lock:
        last_seen = state["mcu_last_seen"]
        return {
            "session_id": SESSION_ID,
            "mcu_alive": last_seen is not None and time.monotonic() - last_seen < MCU_SILENCE_WARN_S,
            "mcu_last_seen_s": None if last_seen is None else round(time.monotonic() - last_seen, 3),
            "servo_ok": state["servo_ok"],
            "firmware_config_ok": state["firmware_config"] is not None,
            "scans_sent": state["scans_sent"],
            "last_scan_id": state["last_scan_id"],
            "last_valid_count": state["last_valid_count"],
            "failure_counts": dict(state["failure_counts"]),
            "assembler": dict(assembler.stats),
        }


def on_scan(scan):
    """스캔 1회가 완성될 때마다 불림: 통계를 갱신하고(처음 3개는 로그 출력) PC로 보냅니다."""
    with state_lock:
        state["scans_sent"] += 1
        state["last_scan_id"] = scan["scan_id"]
        state["last_valid_count"] = scan["valid_count"]
        for s in scan["samples"]:
            if not s["valid"]:
                key = s["failure_reason"]
                state["failure_counts"][key] = state["failure_counts"].get(key, 0) + 1
        first = state["scans_sent"] <= 3
    if first:
        log.info("Scan %d (mcu %s): %d/%d valid, complete=%s, distances_mm=%s",
                 scan["scan_id"], scan["mcu_scan_id"], scan["valid_count"], scan["sample_count"],
                 scan["complete"], [s["distance_mm"] if s["valid"] else s["failure_reason"]
                                    for s in scan["samples"]])
    server.publish(scan)


def touch_mcu():
    """MCU에서 메시지가 왔음을 기록합니다. 끊겼다가 다시 오면 "다시 들어온다"고 로그를 남깁니다."""
    with state_lock:
        state["mcu_last_seen"] = time.monotonic()
        if state["mcu_silent_logged"]:
            state["mcu_silent_logged"] = False
            log.info("MCU data flow resumed")


# --- Bridge 수신 함수들 (Bridge 스레드에서 실행됨. 여기서 Bridge.call 을 부르면 멈출 수 있으므로 금지) ---
# MCU가 측정 1칸을 보냈을 때
def on_radar_sample(mcu_scan_id, index, angle_deg, distance_mm, status, echo_us, offset_ms):
    touch_mcu()
    assembler.add_sample(mcu_scan_id, index, angle_deg, distance_mm, status, echo_us, offset_ms)


# MCU가 스캔 1회(11칸)를 끝냈을 때
def on_radar_scan_done(mcu_scan_id, sample_count, sweep_ms, period_ms):
    touch_mcu()
    assembler.scan_done(mcu_scan_id, sample_count, sweep_ms, period_ms)


# MCU의 1초 "살아 있음" 신호. 가동 시간이 줄어들면 MCU가 재시작된 것, 서보 상태가 나빠지면 경고
def on_radar_heartbeat(uptime_ms, scans_completed, servo_ok, last_status):
    touch_mcu()
    with state_lock:
        previous_uptime = state["mcu_uptime_ms"]
        state["mcu_uptime_ms"] = int(uptime_ms)
        state["mcu_scans_completed"] = int(scans_completed)
        servo_changed = state["servo_ok"] != bool(servo_ok)
        state["servo_ok"] = bool(servo_ok)
    if previous_uptime is not None and uptime_ms < previous_uptime:
        log.warning("MCU uptime went backwards (%s -> %s ms): the MCU was reset", previous_uptime, uptime_ms)
    if servo_changed and not servo_ok:
        log.error("MCU reports SERVO FAULT: servo could not be attached on D9. Check servo wiring/power.")


# --- 시작할 때 쓰는 함수 -----------------------------------------------------------------
def fetch_firmware_config():
    """MCU와 연결이 됐는지, 펌웨어 설정이 맞는지 확인합니다. 펌웨어가 답할 때까지 2초마다 재시도합니다."""
    attempt = 0
    while state["firmware_config"] is None:
        attempt += 1
        try:
            cfg = rp.decode_config(Bridge.call(rp.GET_CONFIG_METHOD, timeout=3))
        except Exception as exc:  # noqa: BLE001 - 해결 방법과 함께 로그로 남김
            if attempt in (1, 5) or attempt % 30 == 0:
                log.warning("radar_get_config failed (attempt %d): %s. Is the sketch flashed and running? "
                            "Check `arduino-app-cli monitor`.", attempt, exc)
            time.sleep(2)
            continue
        with state_lock:
            state["firmware_config"] = cfg
            state["servo_ok"] = bool(cfg["servo_ok"])
        assembler.set_geometry(cfg)
        log.info("Firmware OK: protocol v%d, %d samples from %+d deg step %d deg, range %d-%d mm, "
                 "pins TRIG=D%d ECHO=D%d SERVO=D%d, servo_ok=%s",
                 cfg["protocol_version"], cfg["count"], cfg["start_deg"], cfg["step_deg"],
                 cfg["min_range_mm"], cfg["max_range_mm"], cfg["trig_pin"], cfg["echo_pin"],
                 cfg["servo_pin"], bool(cfg["servo_ok"]))
        if not cfg["servo_ok"]:
            log.error("Servo attach failed on the MCU; samples will carry failure_reason=servo_fault")
        if cfg["count"] != rp.DEFAULT_GEOMETRY["count"]:
            log.warning("Firmware reports %d samples per scan, PC default expects %d",
                        cfg["count"], rp.DEFAULT_GEOMETRY["count"])


# 부품 생성: 스캔 조립기(완성되면 on_scan 호출)와 WebSocket 서버
assembler = ScanAssembler(session_id=SESSION_ID, on_scan=on_scan)
server = StreamServer(port=STREAM_PORT, hello_factory=hello_message, status_factory=status_snapshot)

# MCU가 보내는 3가지 메시지를 위 함수들과 연결
Bridge.provide(rp.SAMPLE_METHOD, on_radar_sample)
Bridge.provide(rp.SCAN_DONE_METHOD, on_radar_scan_done)
Bridge.provide(rp.HEARTBEAT_METHOD, on_radar_heartbeat)
log.info("Bridge handlers registered: %s, %s, %s", rp.SAMPLE_METHOD, rp.SCAN_DONE_METHOD, rp.HEARTBEAT_METHOD)

# 서버 시작. 포트가 이미 쓰이고 있어도 MCU 스캔은 계속되므로, 앱을 멈추지 않고 오류 로그만 남김
try:
    server.start()
except RuntimeError as exc:
    log.error("%s. Another process may be using port %d; set RADAR_STREAM_PORT or stop it. "
              "Scanning on the MCU continues, but no PC can receive data.", exc, STREAM_PORT)

# 펌웨어 설정 확인은 별도 스레드에서 (Bridge 스레드 안에서 Bridge.call 을 하면 안 되기 때문)
threading.Thread(target=fetch_firmware_config, name="radar-config", daemon=True).start()

_last_stats = [time.monotonic()]
_last_heartbeat = [0.0]


def loop():
    """App Lab이 0.2초마다 반복 호출하는 함수.

    - 오래 멈춘 미완성 스캔을 내보내고 (3초 시간 초과)
    - 1초마다 PC에 heartbeat를 보내고
    - MCU가 5초 넘게 조용하면 경고하고
    - 30초마다 통계를 로그로 남깁니다.
    """
    now = time.monotonic()
    assembler.check_timeout()
    snapshot = status_snapshot()
    if now - _last_heartbeat[0] >= 1.0:
        _last_heartbeat[0] = now
        server.publish({"type": "heartbeat", "schema_version": rp.SCHEMA_VERSION,
                        "linux_time": round(time.time(), 6), "clients": server.client_count, **snapshot})
    with state_lock:
        last_seen = state["mcu_last_seen"]
        silent = (last_seen is None or now - last_seen > MCU_SILENCE_WARN_S) and not state["mcu_silent_logged"]
        if silent and now - _start > MCU_SILENCE_WARN_S:
            state["mcu_silent_logged"] = True
        else:
            silent = False
    if silent:
        log.error("No data from the MCU for more than %.0f s. Check that the sketch compiled and is running "
                  "(arduino-app-cli monitor) and that the Bridge method names match.", MCU_SILENCE_WARN_S)
    if now - _last_stats[0] >= STATS_PERIOD_S:
        _last_stats[0] = now
        log.info("Stats: scans_sent=%d last_valid=%s/%d clients=%d failures=%s assembler=%s stream=%s",
                 snapshot["scans_sent"], snapshot["last_valid_count"], assembler.geometry["count"],
                 server.client_count, snapshot["failure_counts"], snapshot["assembler"], server.stats)
    time.sleep(0.2)


_start = time.monotonic()
App.run(user_loop=loop)  # App Lab 실행 환경에 loop 함수를 맡기고 계속 실행
