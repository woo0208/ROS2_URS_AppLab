"""radar-ros2 App entry point (UNO Q Linux side).

Data path: MCU sketch --Bridge.notify--> ScanAssembler --> StreamServer (WebSocket JSON)
--> external PC ROS 2 receiver. The MCU scans on its own; this process only relays, so
PC disconnects never stop the sensor. Logs are visible with `arduino-app-cli app logs`.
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

STREAM_PORT = int(os.environ.get("RADAR_STREAM_PORT", "8765"))
MCU_SILENCE_WARN_S = 5.0
STATS_PERIOD_S = 30.0

SESSION_ID = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()) + f"-{os.getpid()}"

state = {
    "firmware_config": None,
    "mcu_last_seen": None,       # monotonic time of the last Bridge message from the MCU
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
    with state_lock:
        state["mcu_last_seen"] = time.monotonic()
        if state["mcu_silent_logged"]:
            state["mcu_silent_logged"] = False
            log.info("MCU data flow resumed")


# --- Bridge handlers (run on the Bridge thread; must not call Bridge.call) ---------------
def on_radar_sample(mcu_scan_id, index, angle_deg, distance_mm, status, echo_us, offset_ms):
    touch_mcu()
    assembler.add_sample(mcu_scan_id, index, angle_deg, distance_mm, status, echo_us, offset_ms)


def on_radar_scan_done(mcu_scan_id, sample_count, sweep_ms, period_ms):
    touch_mcu()
    assembler.scan_done(mcu_scan_id, sample_count, sweep_ms, period_ms)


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


# --- startup helpers ------------------------------------------------------------------
def fetch_firmware_config():
    """Verify the Bridge link and the firmware geometry; retries until the sketch answers."""
    attempt = 0
    while state["firmware_config"] is None:
        attempt += 1
        try:
            cfg = rp.decode_config(Bridge.call(rp.GET_CONFIG_METHOD, timeout=3))
        except Exception as exc:  # noqa: BLE001 - logged with remediation hints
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


assembler = ScanAssembler(session_id=SESSION_ID, on_scan=on_scan)
server = StreamServer(port=STREAM_PORT, hello_factory=hello_message, status_factory=status_snapshot)

Bridge.provide(rp.SAMPLE_METHOD, on_radar_sample)
Bridge.provide(rp.SCAN_DONE_METHOD, on_radar_scan_done)
Bridge.provide(rp.HEARTBEAT_METHOD, on_radar_heartbeat)
log.info("Bridge handlers registered: %s, %s, %s", rp.SAMPLE_METHOD, rp.SCAN_DONE_METHOD, rp.HEARTBEAT_METHOD)

try:
    server.start()
except RuntimeError as exc:
    log.error("%s. Another process may be using port %d; set RADAR_STREAM_PORT or stop it. "
              "Scanning on the MCU continues, but no PC can receive data.", exc, STREAM_PORT)

threading.Thread(target=fetch_firmware_config, name="radar-config", daemon=True).start()

_last_stats = [time.monotonic()]
_last_heartbeat = [0.0]


def loop():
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
App.run(user_loop=loop)
