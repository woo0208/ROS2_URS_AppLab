"""radar_ws_receiver: WebSocket client for the UNO Q radar stream -> ROS 2 /scan.

Connects out to ws://<board_host>:<board_port>/radar (plain outbound TCP, so it works from
WSL2's default NAT networking), validates every scan against schema v1, and publishes:
  /scan                     sensor_msgs/LaserScan   (Best Effort, frame radar_link, 11 slots)
  /radar/scan_info          diagnostic_msgs/DiagnosticArray (Reliable; scan_id, failure reasons...)
  /radar/connection_status  std_msgs/String (Reliable, transient local): CONNECTING/CONNECTED/DISCONNECTED
  /diagnostics              diagnostic_msgs/DiagnosticArray (1 Hz receiver health)
Reconnects automatically with a bounded back-off.
"""

import asyncio
import json
import threading
import time

import rclpy
import rclpy.executors
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from radar_ros2_pc.scan_schema import ScanRejected, ScanValidator

try:
    import websockets
except ImportError:  # pragma: no cover - reported at startup with an install hint
    websockets = None


def _kv(key, value):
    return KeyValue(key=str(key), value="" if value is None else str(value))


class RadarReceiver(Node):
    def __init__(self):
        super().__init__("radar_ws_receiver")
        self.host = self.declare_parameter("board_host", "192.168.0.194").value
        self.port = int(self.declare_parameter("board_port", 8765).value)
        self.path = self.declare_parameter("board_path", "/radar").value
        self.frame_id = self.declare_parameter("frame_id", "radar_link").value
        self.data_timeout_s = float(self.declare_parameter("data_timeout_s", 3.0).value)
        self.reconnect_min_s = float(self.declare_parameter("reconnect_min_s", 1.0).value)
        self.reconnect_max_s = float(self.declare_parameter("reconnect_max_s", 5.0).value)
        self.connect_timeout_s = float(self.declare_parameter("connect_timeout_s", 5.0).value)
        expected = int(self.declare_parameter("expected_sample_count", 11).value)
        tolerance = float(self.declare_parameter("angle_tolerance_deg", 0.5).value)
        self.range_min = float(self.declare_parameter("range_min_m", 0.02).value)
        self.range_max = float(self.declare_parameter("range_max_m", 2.0).value)
        self.validator = ScanValidator(expected, tolerance, self.range_min, self.range_max)
        self.uri = f"ws://{self.host}:{self.port}{self.path}"

        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.info_pub = self.create_publisher(DiagnosticArray, "/radar/scan_info",
                                              QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.conn_pub = self.create_publisher(String, "/radar/connection_status",
                                              QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                         durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        self.state = ""
        self._stop = threading.Event()
        self.stats = {"connects": 0, "disconnects": 0, "messages": 0, "scans_published": 0,
                      "heartbeats": 0, "rejected": {}, "out_of_order_reordered": 0, "incomplete": 0}
        self.last_message_at = None
        self.last_heartbeat = {}
        self.server_hello = {}
        self._last_stats_log = time.monotonic()
        self._set_state("CONNECTING")
        self.create_timer(1.0, self._publish_diagnostics)

        if websockets is None:
            self.get_logger().fatal("Python package 'websockets' missing: sudo apt install python3-websockets")
            raise SystemExit(2)
        self._thread = threading.Thread(target=self._run_loop, name="ws-client", daemon=True)
        self._thread.start()
        self.get_logger().info(f"Receiving radar stream from {self.uri} (data timeout {self.data_timeout_s:.1f} s)")

    # -- state ---------------------------------------------------------------------------
    def _set_state(self, state):
        if state == self.state:
            return
        self.state = state
        self._safe_publish(self.conn_pub, String(data=state))

    def _safe_publish(self, publisher, msg):
        """Publish from the WebSocket thread; ignore the race with rclpy shutdown."""
        if self._stop.is_set() or not rclpy.ok(context=self.context):
            return
        try:
            publisher.publish(msg)
        except Exception:  # noqa: BLE001 - context invalidated during shutdown
            pass

    def stop(self):
        self._stop.set()
        try:
            self._thread.join(timeout=2)  # daemon thread: never block shutdown on it
        except KeyboardInterrupt:
            pass

    # -- asyncio client --------------------------------------------------------------------
    def _run_loop(self):
        asyncio.run(self._client())

    async def _client(self):
        delay = self.reconnect_min_s
        while not self._stop.is_set():
            self._set_state("CONNECTING")
            try:
                async with websockets.connect(self.uri, open_timeout=self.connect_timeout_s, ping_interval=5,
                                              ping_timeout=10, close_timeout=2, max_size=1 << 20) as ws:
                    self.stats["connects"] += 1
                    self._set_state("CONNECTED")
                    self.get_logger().info(f"Connected to {self.uri}")
                    delay = self.reconnect_min_s
                    while not self._stop.is_set():
                        try:
                            text = await asyncio.wait_for(ws.recv(), timeout=self.data_timeout_s)
                        except asyncio.TimeoutError:
                            self.get_logger().warning(
                                f"No data from {self.uri} for {self.data_timeout_s:.1f} s; reconnecting")
                            break
                        self._handle_text(text)
            except (OSError, asyncio.TimeoutError) as exc:
                self.get_logger().warning(f"Cannot connect to {self.uri}: {exc!r}. Check that the App is running "
                                          f"on the UNO Q, the IP is right and port {self.port} is reachable.",
                                          throttle_duration_sec=15.0)
            except Exception as exc:  # noqa: BLE001 - websockets closes/protocol errors
                self.get_logger().warning(f"Connection to {self.uri} lost: {exc!r}")
            if self.state == "CONNECTED":
                self.stats["disconnects"] += 1
            self._set_state("DISCONNECTED")
            if self._stop.is_set():
                break
            await asyncio.sleep(delay)
            delay = min(self.reconnect_max_s, delay * 2)

    # -- messages ----------------------------------------------------------------------------
    def _handle_text(self, text):
        self.stats["messages"] += 1
        self.last_message_at = time.monotonic()
        try:
            msg = json.loads(text)
        except ValueError:
            self._reject("bad_json", text[:80])
            return
        kind = msg.get("type") if isinstance(msg, dict) else None
        if kind == "scan":
            self._handle_scan(msg)
        elif kind == "heartbeat":
            self.stats["heartbeats"] += 1
            self.last_heartbeat = msg
            if msg.get("mcu_alive") is False:
                self.get_logger().warning("Board reports the MCU is silent (no samples); check the sketch",
                                          throttle_duration_sec=10.0)
        elif kind == "hello":
            self.server_hello = msg
            g = msg.get("geometry", {})
            self.get_logger().info(f"Server hello: {msg.get('server')} session={msg.get('session_id')} geometry="
                                   f"{g.get('count')} samples from {g.get('start_deg')} deg step {g.get('step_deg')} deg")
            if g.get("count") not in (None, self.validator.expected_count):
                self.get_logger().error(f"Board sends {g.get('count')} samples per scan but expected_sample_count="
                                        f"{self.validator.expected_count}; scans will be rejected")

    def _reject(self, reason, detail):
        self.stats["rejected"][reason] = self.stats["rejected"].get(reason, 0) + 1
        self.get_logger().warning(f"Rejected message ({reason}): {detail}", throttle_duration_sec=2.0)

    def _handle_scan(self, msg):
        try:
            scan = self.validator.validate(msg)
        except ScanRejected as exc:
            self._reject(exc.reason, exc.detail)
            return
        if not scan["was_ordered"]:
            self.stats["out_of_order_reordered"] += 1
        if not scan["complete"]:
            self.stats["incomplete"] += 1
        stamp = self.get_clock().now().to_msg()

        info = DiagnosticArray()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        status = DiagnosticStatus(level=DiagnosticStatus.OK if scan["complete"] else DiagnosticStatus.WARN,
                                  name="radar/scan", hardware_id="uno-q-hc-sr04",
                                  message="complete" if scan["complete"] else "incomplete")
        status.values = [
            _kv("scan_id", scan["scan_id"]), _kv("session_id", scan["session_id"]),
            _kv("mcu_scan_id", scan["mcu_scan_id"]), _kv("complete", int(scan["complete"])),
            _kv("valid_count", scan["valid_count"]), _kv("sample_count", len(scan["ranges"])),
            _kv("failure_reasons", ",".join(scan["failure_reasons"])),
            _kv("distance_mm", ",".join("" if d is None else str(d) for d in scan["distances_mm"])),
            _kv("echo_us", ",".join("" if e is None else str(e) for e in scan["echo_us"])),
            _kv("linux_time", scan["linux_time"]), _kv("sweep_ms", scan["sweep_ms"]),
            _kv("period_ms", scan["period_ms"]),
        ]
        info.status = [status]
        self._safe_publish(self.info_pub, info)  # before /scan, same stamp: the monitor joins them for CSV

        ls = LaserScan()
        ls.header.stamp = stamp
        ls.header.frame_id = self.frame_id
        ls.angle_min = scan["angle_min_rad"]
        ls.angle_max = scan["angle_max_rad"]
        ls.angle_increment = scan["angle_increment_rad"]
        ls.time_increment = scan["time_increment_s"]
        ls.scan_time = scan["scan_time_s"]
        ls.range_min = self.range_min
        ls.range_max = self.range_max
        ls.ranges = [float(r) for r in scan["ranges"]]
        self._safe_publish(self.scan_pub, ls)
        self.stats["scans_published"] += 1
        if self.stats["scans_published"] <= 3:
            self.get_logger().info(f"Published /scan #{scan['scan_id']}: {scan['valid_count']}/{len(ls.ranges)} valid")

    # -- diagnostics -------------------------------------------------------------------------
    def _publish_diagnostics(self):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        level = DiagnosticStatus.OK if self.state == "CONNECTED" else DiagnosticStatus.ERROR
        st = DiagnosticStatus(level=level, name="radar/ws_receiver", hardware_id=self.uri, message=self.state)
        age = None if self.last_message_at is None else round(time.monotonic() - self.last_message_at, 2)
        st.values = [_kv("uri", self.uri), _kv("state", self.state), _kv("last_message_age_s", age),
                     _kv("mcu_alive", self.last_heartbeat.get("mcu_alive")),
                     _kv("board_last_valid_count", self.last_heartbeat.get("last_valid_count"))]
        st.values += [_kv(k, v) for k, v in self.stats.items()]
        arr.status = [st]
        self.diag_pub.publish(arr)
        if time.monotonic() - self._last_stats_log > 30.0:
            self._last_stats_log = time.monotonic()
            self.get_logger().info(f"Receiver stats: state={self.state} {self.stats}")


def main(args=None):
    rclpy.init(args=args)
    node = RadarReceiver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.stop()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
