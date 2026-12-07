"""Link loss and recovery on the board side (the case the removed WebSocket reconnect test covered):
the simulated Arduino Router (mcu_sim --drop-after) disappears for 4 s after every 8 scans.

Expected: radar_node reports DISCONNECTED on /radar/connection_status after link_timeout_ms, the PC's
obstacle_monitor expires the view (UNKNOWN, NO DATA markers, no stale points), and when the Router is
back radar_node reconnects by itself (CONNECTED) and /scan resumes without restarting anything.
"""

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
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

SOCKET = os.path.join(tempfile.mkdtemp(prefix="radar_reconnect_test_"), "router.sock")
DEMO = os.path.join(get_package_share_directory("ultrasonic_radar"), "sim", "demo.urs.txt")
MCU_SIM = os.path.join(get_package_prefix("ultrasonic_radar"), "lib", "ultrasonic_radar", "mcu_sim")


@pytest.mark.launch_test
def generate_test_description():
    mcu = launch.actions.ExecuteProcess(
        cmd=[MCU_SIM, SOCKET, "--urs", DEMO, "--speed", "4", "--loop", "--drop-after", "8", "--down-time", "4"],
        name="mcu_sim", output="screen")
    board = launch_ros.actions.Node(
        package="ultrasonic_radar", executable="radar_node", name="radar_node", output="screen",
        parameters=[{"router_socket": SOCKET, "source": "MOCK", "link_timeout_ms": 1000}])
    monitor = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="obstacle_monitor", name="obstacle_monitor", output="screen",
        parameters=[{"csv_enabled": False, "scan_timeout_s": 2.0}])
    return launch.LaunchDescription([
        mcu, launch.actions.TimerAction(period=0.5, actions=[board]), monitor,
        launch_testing.actions.ReadyToTest()])


class TestReconnect(unittest.TestCase):
    def test_outage_is_reported_and_recovered(self):
        rclpy.init()
        n = rclpy.create_node("reconnect_probe")
        events = []  # (time, kind, value) in arrival order
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(LaserScan, "/scan", lambda m: events.append((time.monotonic(), "scan", None)),
                              qos_profile_sensor_data)
        n.create_subscription(String, "/radar/connection_status",
                              lambda m: events.append((time.monotonic(), "link", m.data)), latched)
        n.create_subscription(String, "/radar/risk_level",
                              lambda m: events.append((time.monotonic(), "risk", m.data)), 10)
        n.create_subscription(MarkerArray, "/radar/markers",
                              lambda m: events.append((time.monotonic(), "markers", m)), 50)
        end = time.monotonic() + 16.0  # 8 scans (~2.6 s) + 4 s outage + recovery, twice
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.05)
        n.destroy_node()
        rclpy.shutdown()

        links = [v for _, k, v in events if k == "link"]
        self.assertIn("DISCONNECTED", links)
        first_down = next(t for t, k, v in events if k == "link" and v == "DISCONNECTED")
        before = [t for t, k, _ in events if k == "scan" and t < first_down]
        self.assertGreaterEqual(len(before), 5, "scans flowed before the outage")
        self.assertIn("CONNECTED", [v for t, k, v in events if k == "link" and t > first_down],
                      "radar_node reconnected by itself")
        after = [t for t, k, _ in events if k == "scan" and t > first_down]
        self.assertGreaterEqual(len(after), 5, "/scan resumed after the outage")

        # The PC view expired during the outage: UNKNOWN risk and a NO DATA status, no current points.
        outage_end = min(after)
        risks = [v for t, k, v in events if k == "risk" and first_down <= t <= outage_end]
        self.assertIn("UNKNOWN", risks)
        words = {m.text for t, k, arr in events if k == "markers" and first_down <= t <= outage_end
                 for m in arr.markers if m.ns == "status" and m.action == 0}
        self.assertIn("NO", words)
        self.assertIn("DATA", words)
        stale = [m for t, k, arr in events if k == "markers" and first_down + 1.5 < t < outage_end
                 for m in arr.markers if m.ns == "current_points" and m.action == 0]
        self.assertEqual(stale, [], "no measurement points while the board link is down")


@launch_testing.post_shutdown_test()
class TestReconnectShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])
