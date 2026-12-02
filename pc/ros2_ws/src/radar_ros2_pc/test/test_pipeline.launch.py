"""Integration test (Stage C): mock WebSocket source -> C++ radar_ws_receiver -> /scan -> C++
obstacle_monitor -> markers + alerts + CSV. Covers required tests 14, 21, 23, 24 and the receiver
side of 5-8, 17, plus the endpoint QoS of the running graph."""

import csv
import glob
import math
import os
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import DurabilityPolicy as Durability
from rclpy.qos import ReliabilityPolicy as Reliability
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

PORT = 18801
CSV_DIR = tempfile.mkdtemp(prefix="radar_pipeline_test_")


@pytest.mark.launch_test
def generate_test_description():
    mock = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="mock_radar_server", name="mock_radar_server", output="screen",
        arguments=["--port", str(PORT), "--scenario", "approaching", "--period", "0.25",
                   "--faults", "wrong_count,out_of_order,duplicate,incomplete,angle_mismatch", "--fault-every", "3"])
    receiver = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="radar_ws_receiver", name="radar_ws_receiver", output="screen",
        parameters=[{"board_host": "127.0.0.1", "board_port": PORT, "data_timeout_s": 2.0}])
    monitor = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="obstacle_monitor", name="obstacle_monitor", output="screen",
        parameters=[{"csv_output_dir": CSV_DIR, "scan_timeout_s": 2.0}])
    return launch.LaunchDescription([mock, receiver, monitor, launch_testing.actions.ReadyToTest()]), {
        "mock": mock, "receiver": receiver, "monitor": monitor}


class TestPipeline(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("pipeline_test_probe")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def collect(self, seconds):
        scans, markers, risks, approaches, alerts, conn, diags = [], [], [], [], [], [], []
        n = self.node
        subs = [
            n.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data),
            n.create_subscription(MarkerArray, "/radar/markers", markers.append, 10),
            n.create_subscription(String, "/radar/risk_level", lambda m: risks.append(m.data), 10),
            n.create_subscription(String, "/radar/approach_status", lambda m: approaches.append(m.data), 10),
            n.create_subscription(DiagnosticArray, "/radar/obstacle_alert", alerts.append, 10),
            n.create_subscription(String, "/radar/connection_status", lambda m: conn.append(m.data),
                                  QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                             durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            n.create_subscription(DiagnosticArray, "/diagnostics", diags.append, 10),
        ]
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
        for s in subs:
            n.destroy_subscription(s)
        return scans, markers, risks, approaches, alerts, conn, diags

    def test_receiver_is_the_cpp_node(self):
        exe = os.path.join(get_package_prefix("radar_ros2_pc"), "lib", "radar_ros2_pc", "radar_ws_receiver")
        with open(exe, "rb") as f:
            self.assertEqual(f.read(4), b"\x7fELF", "radar_ws_receiver must be the compiled C++ executable")

    def test_end_to_end(self):
        scans, markers, risks, approaches, alerts, conn, diags = self.collect(12.0)

        # 23. publisher/subscriber integration: /scan arrives with the production geometry.
        self.assertGreater(len(scans), 10, "no /scan received from receiver")
        s = scans[-1]
        self.assertEqual(s.header.frame_id, "radar_link")
        self.assertEqual(len(s.ranges), 11)
        self.assertAlmostEqual(s.angle_min, math.radians(-75), places=4)
        self.assertAlmostEqual(s.angle_increment, math.radians(15), places=4)
        self.assertAlmostEqual(s.angle_max, math.radians(75), places=4)
        self.assertIn("CONNECTED", conn)

        # 24. visualization topic: the redesigned namespaces; diagnostic rays are off by default.
        self.assertGreater(len(markers), 5)
        namespaces = {m.ns for arr in markers for m in arr.markers}
        for ns in ("guides", "current_points", "history", "nearest", "status"):
            self.assertIn(ns, namespaces)
        self.assertNotIn("rays", namespaces)
        # Current points are exactly the valid ranges of the /scan with the same stamp.
        by_stamp = {(m.header.stamp.sec, m.header.stamp.nanosec): m for m in scans}
        checked = 0
        for arr in markers:
            cur = [m for m in arr.markers if m.ns == "current_points" and m.action == 0]
            if not cur:
                continue
            key = (cur[0].header.stamp.sec, cur[0].header.stamp.nanosec)
            if key not in by_stamp:
                continue
            sc = by_stamp[key]
            expected = [(r * math.cos(sc.angle_min + i * sc.angle_increment),
                         r * math.sin(sc.angle_min + i * sc.angle_increment))
                        for i, r in enumerate(sc.ranges) if math.isfinite(r) and sc.range_min <= r <= sc.range_max]
            got = [(p.x, p.y) for p in cur[0].points]
            self.assertEqual(len(got), len(expected))
            for (gx, gy), (ex, ey) in zip(got, expected):
                self.assertAlmostEqual(gx, ex, places=5)
                self.assertAlmostEqual(gy, ey, places=5)
            checked += 1
        self.assertGreater(checked, 5)
        # The mock is labeled as such in RViz (status line 60.., one marker per word).
        labels = [m.text for arr in markers for m in arr.markers if m.ns == "status" and m.id == 60 and m.action == 0]
        self.assertTrue(labels and all(t == "MOCK" for t in labels), labels[:3])
        # RViz2 draws spaces ~0.5 m wide whatever the text size: text markers never contain one.
        texts = [m.text for arr in markers for m in arr.markers if m.type == 9 and m.action == 0]
        self.assertTrue(texts)
        self.assertFalse([t for t in texts if " " in t])

        # 14. approaching target detected through the whole pipeline; risk escalates to DANGER.
        self.assertIn("APPROACHING", approaches)
        self.assertIn("DANGER", risks)
        self.assertTrue(any(st.values for a in alerts for st in a.status))

        # Faults injected by the mock were rejected by the receiver (5, 7, 17) or accepted (6, 8).
        rejected, implementation = {}, ""
        for d in diags:
            for st in d.status:
                if st.name == "radar/ws_receiver":
                    for kv in st.values:
                        if kv.key == "rejected":
                            rejected = kv.value
                        if kv.key == "implementation":
                            implementation = kv.value
        self.assertIn("sample_count", rejected)
        self.assertIn("duplicate_scan_id", rejected)
        self.assertIn("angle_mismatch", rejected)
        self.assertIn("rclcpp", implementation)

    def test_endpoint_qos(self):
        """18. QoS of the running graph, as `ros2 topic info -v` would report it."""
        n = self.node
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and not n.get_publishers_info_by_topic("/radar/markers"):
            rclpy.spin_once(n, timeout_sec=0.1)

        def pub(topic):
            infos = n.get_publishers_info_by_topic(topic)
            self.assertEqual(len(infos), 1, topic)
            return infos[0]

        scan = pub("/scan")
        self.assertEqual(scan.node_name, "radar_ws_receiver")
        self.assertEqual(scan.qos_profile.reliability, Reliability.BEST_EFFORT)
        conn = pub("/radar/connection_status")
        self.assertEqual(conn.qos_profile.reliability, Reliability.RELIABLE)
        self.assertEqual(conn.qos_profile.durability, Durability.TRANSIENT_LOCAL)
        self.assertEqual(pub("/radar/scan_info").qos_profile.reliability, Reliability.RELIABLE)
        markers = pub("/radar/markers")
        self.assertEqual(markers.node_name, "obstacle_monitor")
        self.assertEqual(markers.qos_profile.reliability, Reliability.RELIABLE)
        # obstacle_monitor subscribes to /scan Best Effort: compatible with the publisher.
        subs = [s for s in n.get_subscriptions_info_by_topic("/scan") if s.node_name == "obstacle_monitor"]
        self.assertEqual(len(subs), 1)
        self.assertEqual(subs[0].qos_profile.reliability, Reliability.BEST_EFFORT)


@launch_testing.post_shutdown_test()
class TestCsvAfterShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])

    # 21. CSV output validation.
    def test_csv_files(self):
        raw_files = glob.glob(os.path.join(CSV_DIR, "radar_raw_*.csv"))
        summary_files = glob.glob(os.path.join(CSV_DIR, "radar_summary_*.csv"))
        self.assertEqual(len(raw_files), 1, raw_files)
        self.assertEqual(len(summary_files), 1, summary_files)
        with open(raw_files[0], newline="") as f:
            raw = list(csv.DictReader(f))
        with open(summary_files[0], newline="") as f:
            summary = list(csv.DictReader(f))
        self.assertEqual(list(raw[0].keys())[:9], ["scan_id", "timestamp", "ros_stamp_ns", "session_id", "sample_index",
                                                    "angle_deg", "distance_mm", "valid", "failure_reason"])
        self.assertIn("minimum_distance_m", summary[0])
        scan_rows = [r for r in summary if r["scan_id"]]
        self.assertGreater(len(scan_rows), 10)
        self.assertEqual(len(raw) % 11, 0)
        self.assertEqual(len(raw), 11 * len([r for r in summary if r["event"] != "data_expired" and
                                             not r["event"].startswith("data_expired")]))
        # raw and summary refer to the same scans
        self.assertEqual({r["scan_id"] for r in raw if r["scan_id"]}, {r["scan_id"] for r in scan_rows})
        for r in raw:
            if r["valid"] == "1":
                self.assertTrue(20 <= int(r["distance_mm"]) <= 2000)
                self.assertEqual(r["failure_reason"], "")
            else:
                self.assertEqual(r["distance_mm"], "")  # invalid is never written as 0
                self.assertNotEqual(r["failure_reason"], "")
        self.assertIn("missing", {r["failure_reason"] for r in raw})       # incomplete scans logged
        self.assertTrue(any(r["approach_status"] == "APPROACHING" for r in summary))
        for r in scan_rows:
            if r["valid_count"] == "0":
                self.assertEqual(r["minimum_distance_m"], "")
            else:
                self.assertGreater(float(r["minimum_distance_m"]), 0.0)
        ids = [int(r["scan_id"]) for r in scan_rows]
        self.assertEqual(ids, sorted(ids))
        self.assertEqual(len(ids), len(set(ids)), "duplicate scan ids logged")
