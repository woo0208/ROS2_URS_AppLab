"""One-command interface in mock mode: radar_pc.launch.py source:=mock (what `scripts/run_pc.sh --mock`
starts), without RViz. The synthetic demo (board share sim/demo.urs.txt: safe -> a target approaches ->
DANGER -> leaves -> half the slots time out) is served by the simulated MCU (mcu_sim, the firmware's own
URS RPC code) to the board's radar_node, which publishes over DDS to obstacle_monitor.

Checks the whole pipeline: /scan geometry, risk and approach, markers equal to /scan, the MOCK label,
QoS of the running graph, the single static TF, the board link state and the CSV files."""

import csv
import glob
import math
import os
import tempfile
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.qos import DurabilityPolicy as Durability
from rclpy.qos import ReliabilityPolicy as Reliability
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

CSV_DIR = tempfile.mkdtemp(prefix="radar_launch_mock_test_")
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(get_package_share_directory("radar_ros2_pc"), "launch", "radar_pc.launch.py")
    include = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file),
        launch_arguments={"source": "mock", "mock_speed": "4", "rviz": "false",
                          "csv_output_dir": CSV_DIR}.items())
    return launch.LaunchDescription([include, launch_testing.actions.ReadyToTest()])


class TestMockPipeline(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("launch_mock_probe")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_1_end_to_end(self):
        n = self.node
        scans, markers, risks, approaches, alerts, links, tf = [], [], [], [], [], [], []
        n.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
        n.create_subscription(MarkerArray, "/radar/markers", markers.append, 50)
        n.create_subscription(String, "/radar/risk_level", lambda m: risks.append(m.data), 10)
        n.create_subscription(String, "/radar/approach_status", lambda m: approaches.append(m.data), 10)
        n.create_subscription(DiagnosticArray, "/radar/obstacle_alert", alerts.append, 10)
        n.create_subscription(String, "/radar/connection_status", lambda m: links.append(m.data), LATCHED)
        n.create_subscription(TFMessage, "/tf_static", tf.append, LATCHED)
        end = time.monotonic() + 13.0  # demo at x4: ~0.33 s per scan; the approach ends near scan 19
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
        names = set(n.get_node_names())

        # The board's radar_node and the analysis run; the WebSocket receiver is gone.
        self.assertIn("radar_node", names)
        self.assertIn("obstacle_monitor", names)
        self.assertNotIn("radar_ws_receiver", names)

        # /scan with the production geometry, from the simulated MCU through radar_node.
        self.assertGreater(len(scans), 20, "no /scan from radar_node")
        s = scans[-1]
        self.assertEqual(s.header.frame_id, "radar_link")
        self.assertEqual(len(s.ranges), 11)
        self.assertAlmostEqual(s.angle_min, math.radians(-75), places=4)
        self.assertAlmostEqual(s.angle_increment, math.radians(15), places=4)
        self.assertAlmostEqual(s.angle_max, math.radians(75), places=4)
        self.assertTrue(any(math.isnan(r) for r in s.ranges), "the demo's invalid slot is NaN")
        self.assertEqual(links[-1:], ["CONNECTED"])

        # Exactly one parent for radar_link: the board node's radar_base.
        frames = {(t.header.frame_id, t.child_frame_id) for m in tf for t in m.transforms}
        self.assertEqual(frames, {("radar_base", "radar_link")})

        # Markers: the redesigned namespaces; current points are the valid ranges of the same /scan.
        namespaces = {m.ns for arr in markers for m in arr.markers}
        for ns in ("guides", "current_points", "history", "nearest", "status"):
            self.assertIn(ns, namespaces)
        self.assertNotIn("rays", namespaces)
        by_stamp = {(m.header.stamp.sec, m.header.stamp.nanosec): m for m in scans}
        checked = 0
        for arr in markers:
            cur = [m for m in arr.markers if m.ns == "current_points" and m.action == 0]
            if not cur or (cur[0].header.stamp.sec, cur[0].header.stamp.nanosec) not in by_stamp:
                continue
            sc = by_stamp[(cur[0].header.stamp.sec, cur[0].header.stamp.nanosec)]
            expected = [(r * math.cos(sc.angle_min + i * sc.angle_increment),
                         r * math.sin(sc.angle_min + i * sc.angle_increment))
                        for i, r in enumerate(sc.ranges) if math.isfinite(r)]
            got = [(p.x, p.y) for p in cur[0].points]
            self.assertEqual(len(got), len(expected))
            for (gx, gy), (ex, ey) in zip(got, expected):
                self.assertAlmostEqual(gx, ex, places=5)
                self.assertAlmostEqual(gy, ey, places=5)
            checked += 1
        self.assertGreater(checked, 15)
        # Simulated data is labeled (status line 60.., one marker per word), never shown as live.
        labels = [m.text for arr in markers for m in arr.markers if m.ns == "status" and m.id == 60 and m.action == 0]
        self.assertTrue(labels and all(t == "MOCK" for t in labels), labels[:3])
        texts = [m.text for arr in markers for m in arr.markers if m.type == 9 and m.action == 0]
        self.assertTrue(texts)
        self.assertFalse([t for t in texts if " " in t], "RViz2 draws spaces ~0.5 m wide")

        # The approaching target is detected and the risk escalates to DANGER.
        self.assertIn("APPROACHING", approaches)
        self.assertIn("SAFE", risks)
        self.assertIn("DANGER", risks)
        self.assertTrue(any(st.values for a in alerts for st in a.status))

    def test_2_endpoint_qos(self):
        """QoS of the running graph, as `ros2 topic info -v` reports it."""
        n = self.node

        def pub(topic):
            infos = n.get_publishers_info_by_topic(topic)
            self.assertEqual(len(infos), 1, topic)
            return infos[0]

        scan = pub("/scan")
        self.assertEqual(scan.node_name, "radar_node")
        self.assertEqual(scan.qos_profile.reliability, Reliability.BEST_EFFORT)
        link = pub("/radar/connection_status")
        self.assertEqual(link.qos_profile.reliability, Reliability.RELIABLE)
        self.assertEqual(link.qos_profile.durability, Durability.TRANSIENT_LOCAL)
        self.assertEqual(pub("/radar/scan_info").qos_profile.reliability, Reliability.RELIABLE)
        markers = pub("/radar/markers")
        self.assertEqual(markers.node_name, "obstacle_monitor")
        self.assertEqual(markers.qos_profile.reliability, Reliability.RELIABLE)
        subs = [s for s in n.get_subscriptions_info_by_topic("/scan") if s.node_name == "obstacle_monitor"]
        self.assertEqual(len(subs), 1)
        self.assertEqual(subs[0].qos_profile.reliability, Reliability.BEST_EFFORT)


@launch_testing.post_shutdown_test()
class TestMockShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])

    def test_csv_files(self):
        raw_files = glob.glob(os.path.join(CSV_DIR, "radar_raw_*.csv"))
        summary_files = glob.glob(os.path.join(CSV_DIR, "radar_summary_*.csv"))
        self.assertEqual((len(raw_files), len(summary_files)), (1, 1))
        with open(raw_files[0], newline="") as f:
            raw = list(csv.DictReader(f))
        with open(summary_files[0], newline="") as f:
            summary = list(csv.DictReader(f))
        self.assertEqual(list(raw[0].keys())[:9], ["scan_id", "timestamp", "ros_stamp_ns", "session_id", "sample_index",
                                                    "angle_deg", "distance_mm", "valid", "failure_reason"])
        scan_rows = [r for r in summary if r["scan_id"]]
        self.assertGreater(len(scan_rows), 20)
        self.assertFalse([r for r in summary if r["event"] == "metadata_missing"], "scan_info joined every scan")
        self.assertEqual(len(raw) % 11, 0)
        self.assertEqual({r["scan_id"] for r in raw}, {r["scan_id"] for r in scan_rows})
        for r in raw:
            self.assertTrue(r["session_id"].startswith("board-mock-"), r["session_id"])
            if r["valid"] == "1":
                self.assertTrue(20 <= int(r["distance_mm"]) <= 2000)
                self.assertEqual(r["failure_reason"], "")
            else:
                self.assertEqual((r["distance_mm"], r["failure_reason"]), ("", "invalid"))  # never 0
        self.assertTrue(any(r["approach_status"] == "APPROACHING" for r in summary))
        ids = [int(r["scan_id"]) for r in scan_rows]
        self.assertEqual(ids, sorted(ids))
        self.assertEqual(len(ids), len(set(ids)), "duplicate scan ids logged")
