"""Recorded-data replay over the network DDS path: radar_pc.launch.py source:=replay (what
`scripts/run_pc.sh --replay` starts) with 45 REAL UNO Q scans (docs/evidence/powered_capture_2_long.json,
converted by scripts/capture_to_urs.py to board share sim/recorded_capture2.urs.txt; 6 invalid slots).

mcu_sim serves them with the firmware's own URS RPC code to the board's C++ radar_node, which publishes
/scan, /radar/scan_info, /radar/connection_status and /tf_static. CMake runs this test with Fast DDS on
UDPv4 only and SUBNET discovery, i.e. the network path two hosts use (no shared memory).
Checks that every recorded value reaches /scan, the markers and the PC CSV unchanged, in order, and
that the data is labeled as a replay. Not covered: Wi-Fi, WSL2/Windows networking, the real MCU.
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
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

REPLAY = os.path.join(get_package_share_directory("ultrasonic_radar"), "sim", "recorded_capture2.urs.txt")
CSV_DIR = tempfile.mkdtemp(prefix="radar_replay_test_")


def f32(x):
    return struct.unpack("f", struct.pack("f", x))[0]


def load_replay():
    scans = []
    for line in open(REPLAY):
        if line.startswith("#") or not line.strip():
            continue
        v = [int(x) for x in line.split()]
        scans.append([(v[2 + 3 * i], v[3 + 3 * i]) for i in range(11)])  # (status, distance_mm)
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
    launch_file = os.path.join(get_package_share_directory("radar_ros2_pc"), "launch", "radar_pc.launch.py")
    include = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file),
        launch_arguments={"source": "replay", "replay_file": REPLAY, "replay_speed": "4", "rviz": "false",
                          "csv_output_dir": CSV_DIR}.items())
    return launch.LaunchDescription([include, launch_testing.actions.ReadyToTest()])


class TestReplay(unittest.TestCase):
    def test_recorded_values_reach_ros_unchanged(self):
        self.assertEqual(len(RECORDED), 45)
        self.assertEqual(os.environ.get("FASTDDS_BUILTIN_TRANSPORTS"), "UDPv4", "network path (set by CMake)")
        rclpy.init()
        n = rclpy.create_node("replay_test_probe")
        scans, infos, markers, risks, tf, links = [], [], [], [], [], []
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
        n.create_subscription(DiagnosticArray, "/radar/scan_info", infos.append, 50)
        n.create_subscription(MarkerArray, "/radar/markers", markers.append, 50)
        n.create_subscription(String, "/radar/risk_level", lambda m: risks.append(m.data), 10)
        n.create_subscription(TFMessage, "/tf_static", tf.append, latched)
        n.create_subscription(String, "/radar/connection_status", lambda m: links.append(m.data), latched)
        end = time.monotonic() + 18.0  # 45 recorded scans at x4 (~14.7 s) + start-up
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.05)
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

        # scan_info (Reliable) carries the recorded values with the same stamp, labeled as a replay.
        info_by_stamp = {}
        for arr in infos:
            kv = {v.key: v.value for v in arr.status[0].values}
            self.assertIn("REPLAY", kv["server"])
            self.assertTrue(kv["session_id"].startswith("board-replay-"), kv["session_id"])
            info_by_stamp[(arr.header.stamp.sec, arr.header.stamp.nanosec)] = kv
        for s, k in zip(scans, idx):
            kv = info_by_stamp[(s.header.stamp.sec, s.header.stamp.nanosec)]
            self.assertEqual(kv["distance_mm"], ",".join(str(mm) if st == 0 else "" for st, mm in RECORDED[k]))
            self.assertEqual(kv["failure_reasons"], ",".join("" if st == 0 else "invalid" for st, _ in RECORDED[k]))

        # The analysis ran on them; markers are exactly the valid samples of each /scan, labeled REPLAY.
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
        words = [m.text for arr in markers for m in arr.markers if m.ns == "status" and m.id == 60 and m.action == 0]
        self.assertTrue(words and all(w == "RECORDED" for w in words), words[:3])

        frames = {(t.header.frame_id, t.child_frame_id) for m in tf for t in m.transforms}
        self.assertEqual(frames, {("radar_base", "radar_link")}, "exactly one parent for radar_link")
        self.assertEqual(links[-1:], ["CONNECTED"])


@launch_testing.post_shutdown_test()
class TestReplayCsv(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])

    def test_pc_csv_holds_the_recorded_values(self):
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
                self.assertTrue(r["session_id"].startswith("board-replay-"))
                if st == 0:
                    self.assertEqual((r["valid"], r["distance_mm"], r["failure_reason"]), ("1", str(mm), ""))
                else:
                    self.assertEqual((r["valid"], r["distance_mm"], r["failure_reason"]), ("0", "", "invalid"))
        summary = list(csv.DictReader(open(summary_files[0], newline="")))
        self.assertFalse([r for r in summary if r["event"] == "metadata_missing"])
