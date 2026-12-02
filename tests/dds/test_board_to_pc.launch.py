"""Board -> DDS -> PC on one machine, run by scripts/test_dds.sh.

The board's C++ radar_node (board/ros2_ws, reused from PROJECT01) reads the emulated PROJECT02
firmware (fake_router --urs: sketch/urs_rpc.hpp fed with 45 recorded UNO Q scans) and publishes
/scan, /radar/scan_info, /radar/connection_status and /tf_static. Fast DDS is limited to UDPv4 with
SUBNET discovery, so the traffic takes the network path two hosts would use. The PC's C++
obstacle_monitor subscribes and writes markers and CSV.
Not covered here: Wi-Fi, WSL2/Windows networking and firewall, the real MCU (TEST_REPORT §9).
"""

import csv
import glob
import math
import os
import struct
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
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.qos import ReliabilityPolicy as Reliability
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

FAKE_ROUTER = os.environ["RADAR_FAKE_ROUTER"]
REPLAY = os.environ["RADAR_URS_REPLAY"]
WORK = tempfile.mkdtemp(prefix="radar_dds_test_")
SOCKET = os.path.join(WORK, "router.sock")
CSV_DIR = os.path.join(WORK, "csv")


def f32(x):
    return struct.unpack("f", struct.pack("f", x))[0]


def load_replay():
    scans = []
    for line in open(REPLAY):
        if line.startswith("#") or not line.strip():
            continue
        v = [int(x) for x in line.split()]
        slots = [v[2 + 3 * i: 5 + 3 * i] for i in range(11)]
        scans.append([(st, mm) for st, mm, _ in slots])
    return scans


RECORDED = load_replay()


def match(ranges):
    """Index of the recorded scan equal to these ranges (radar_node: mm / 1000.0f, NaN if invalid)."""
    for k, rec in enumerate(RECORDED):
        if all((math.isnan(r) if st else r == f32(mm / 1000.0)) for r, (st, mm) in zip(ranges, rec)):
            return k
    return None


@pytest.mark.launch_test
def generate_test_description():
    router = launch.actions.ExecuteProcess(
        cmd=[FAKE_ROUTER, SOCKET, "--urs", REPLAY, "--speed", "4"], output="screen")
    board = launch_ros.actions.Node(
        package="ultrasonic_radar", executable="radar_node", name="radar_node", output="screen",
        parameters=[{"router_socket": SOCKET}])
    pc = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="obstacle_monitor", name="obstacle_monitor", output="screen",
        parameters=[{"csv_output_dir": CSV_DIR, "scan_timeout_s": 4.5}])
    return launch.LaunchDescription([router, board, pc, launch_testing.actions.ReadyToTest()]), {}


class TestBoardToPc(unittest.TestCase):
    def test_scan_over_dds_reaches_the_analysis(self):
        rclpy.init()
        n = rclpy.create_node("dds_test_probe")
        scans, markers, risks, tf, links = [], [], [], [], []
        n.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
        n.create_subscription(MarkerArray, "/radar/markers", markers.append, 50)
        n.create_subscription(String, "/radar/risk_level", lambda m: risks.append(m.data), 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(TFMessage, "/tf_static", tf.append, latched)
        n.create_subscription(String, "/radar/connection_status", lambda m: links.append(m.data), latched)
        end = time.monotonic() + 17.0  # 45 recorded scans at x4 (~14.7 s) + start-up
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.05)
        pubs = n.get_publishers_info_by_topic("/scan")
        subs = [s for s in n.get_subscriptions_info_by_topic("/scan") if s.node_name == "obstacle_monitor"]
        n.destroy_node()
        rclpy.shutdown()

        # Every /scan is a recorded UNO Q scan, in order, without duplicates or gaps.
        idx = [match(s.ranges) for s in scans]
        self.assertNotIn(None, idx)
        self.assertGreaterEqual(len(idx), 40)
        self.assertEqual(idx, list(range(idx[0], idx[0] + len(idx))))
        self.assertTrue(all(s.header.frame_id == "radar_link" and len(s.ranges) == 11 for s in scans))
        self.assertAlmostEqual(scans[0].angle_min, math.radians(-75), places=4)
        self.assertGreaterEqual(sum(math.isnan(r) for s in scans for r in s.ranges), 5)

        # The analysis node ran on them; markers are exactly the valid samples of each /scan.
        self.assertTrue(set(risks) & {"SAFE", "WARNING", "DANGER"})
        by_stamp = {(s.header.stamp.sec, s.header.stamp.nanosec): s for s in scans}
        checked = 0
        for arr in markers:
            cur = [m for m in arr.markers if m.ns == "current_points" and m.action == 0]
            if not cur or (cur[0].header.stamp.sec, cur[0].header.stamp.nanosec) not in by_stamp:
                continue
            s = by_stamp[(cur[0].header.stamp.sec, cur[0].header.stamp.nanosec)]
            valid = [(i, r) for i, r in enumerate(s.ranges) if math.isfinite(r)]
            self.assertEqual(len(cur[0].points), len(valid))
            for p, (i, r) in zip(cur[0].points, valid):
                a = s.angle_min + i * s.angle_increment
                self.assertAlmostEqual(p.x, r * math.cos(a), places=5)
                self.assertAlmostEqual(p.y, r * math.sin(a), places=5)
            checked += 1
        self.assertGreaterEqual(checked, 35)

        # QoS of the DDS link, TF and the board's link state.
        self.assertEqual([p.node_name for p in pubs], ["radar_node"])
        self.assertEqual(pubs[0].qos_profile.reliability, Reliability.BEST_EFFORT)
        self.assertEqual(len(subs), 1)
        self.assertEqual(subs[0].qos_profile.reliability, Reliability.BEST_EFFORT)
        frames = {(t.header.frame_id, t.child_frame_id) for m in tf for t in m.transforms}
        self.assertEqual(frames, {("radar_base", "radar_link")}, "exactly one parent for radar_link")
        self.assertEqual(links[-1], "CONNECTED")


@launch_testing.post_shutdown_test()
class TestCsv(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])

    def test_pc_csv_holds_the_board_values(self):
        raw_files = glob.glob(os.path.join(CSV_DIR, "radar_raw_*.csv"))
        summary_files = glob.glob(os.path.join(CSV_DIR, "radar_summary_*.csv"))
        self.assertEqual((len(raw_files), len(summary_files)), (1, 1))
        rows = list(csv.DictReader(open(raw_files[0], newline="")))
        scans = {}
        for r in rows:
            scans.setdefault(r["scan_id"], []).append(r)
        self.assertGreaterEqual(len(scans), 40)
        for scan_id, group in scans.items():
            self.assertNotEqual(scan_id, "", "scan_info from the board was joined")
            self.assertEqual(len(group), 11)
            group.sort(key=lambda r: int(r["sample_index"]))
            ranges = [int(r["distance_mm"]) / 1000.0 if r["valid"] == "1" else float("nan") for r in group]
            k = match([f32(x) if not math.isnan(x) else x for x in ranges])
            self.assertIsNotNone(k, f"CSV scan {scan_id} is not a recorded scan")
            for r, (st, mm) in zip(group, RECORDED[k]):
                self.assertTrue(r["session_id"].startswith("board-"))
                if st == 0:
                    self.assertEqual((r["valid"], r["distance_mm"], r["failure_reason"]), ("1", str(mm), ""))
                else:
                    self.assertEqual((r["valid"], r["distance_mm"], r["failure_reason"]), ("0", "", "invalid"))
        summary = list(csv.DictReader(open(summary_files[0], newline="")))
        self.assertFalse([r for r in summary if r["event"] == "metadata_missing"])
