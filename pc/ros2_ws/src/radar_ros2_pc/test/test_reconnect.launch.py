"""Integration test: communication disconnection (18), automatic reconnection (19) and marker
expiration on data loss (22) through the real receiver and monitor nodes."""

import csv
import glob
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

PORT = 18802
CSV_DIR = tempfile.mkdtemp(prefix="radar_reconnect_test_")


@pytest.mark.launch_test
def generate_test_description():
    mock = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="mock_radar_server", name="mock_radar_server", output="screen",
        arguments=["--port", str(PORT), "--scenario", "stationary", "--period", "0.3",
                   "--drop-after", "12", "--down-time", "4"])
    receiver = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="radar_ws_receiver", name="radar_ws_receiver", output="screen",
        parameters=[{"board_host": "127.0.0.1", "board_port": PORT, "data_timeout_s": 1.5,
                     "reconnect_min_s": 0.5, "reconnect_max_s": 1.0}])
    monitor = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="obstacle_monitor", name="obstacle_monitor", output="screen",
        parameters=[{"csv_output_dir": CSV_DIR, "scan_timeout_s": 1.5}])
    return launch.LaunchDescription([mock, receiver, monitor, launch_testing.actions.ReadyToTest()]), {}


class TestReconnect(unittest.TestCase):
    def test_disconnect_and_reconnect(self):
        rclpy.init()
        node = rclpy.create_node("reconnect_test_probe")
        events = []  # (t, kind, value)
        t0 = time.monotonic()

        def on_conn(m):
            events.append((time.monotonic() - t0, "conn", m.data))

        def on_scan(m):
            events.append((time.monotonic() - t0, "scan", len(m.ranges)))

        def on_markers(arr):
            if any(m.action == Marker.DELETEALL for m in arr.markers):
                events.append((time.monotonic() - t0, "deleteall", ""))

        node.create_subscription(String, "/radar/connection_status", on_conn,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
        node.create_subscription(MarkerArray, "/radar/markers", on_markers, 10)
        end = time.monotonic() + 25.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()

        conn = [v for _, k, v in events if k == "conn"]
        # CONNECTED -> (DISCONNECTED/CONNECTING ...) -> CONNECTED again
        first = conn.index("CONNECTED")
        self.assertIn("DISCONNECTED", conn[first:], conn)
        drop = first + conn[first:].index("DISCONNECTED")
        self.assertIn("CONNECTED", conn[drop:], f"no reconnection: {conn}")

        t_disc = next(t for t, k, v in events if k == "conn" and v == "DISCONNECTED")
        t_reconn = next(t for t, k, v in events if k == "conn" and v == "CONNECTED" and t > t_disc)
        scans_after = [t for t, k, _ in events if k == "scan" and t > t_reconn]
        self.assertGreater(len(scans_after), 3, "no /scan after reconnection")
        self.assertTrue(any(k == "deleteall" and t >= t_disc - 0.5 for t, k, _ in events),
                        "markers were not cleared after the disconnect")
        print(f"disconnect at {t_disc:.1f}s, reconnect at {t_reconn:.1f}s, {len(scans_after)} scans after; "
              f"states={conn}")


@launch_testing.post_shutdown_test()
class TestAfter(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])

    def test_csv_records_expiry(self):
        summary = glob.glob(os.path.join(CSV_DIR, "radar_summary_*.csv"))
        self.assertEqual(len(summary), 1)
        with open(summary[0], newline="") as f:
            rows = list(csv.DictReader(f))
        expired = [r for r in rows if r["event"].startswith("data_expired")]
        self.assertTrue(expired, "no data_expired event row in summary CSV")
        self.assertEqual(expired[0]["risk_level"], "UNKNOWN")
        self.assertEqual(expired[0]["minimum_distance_m"], "")
