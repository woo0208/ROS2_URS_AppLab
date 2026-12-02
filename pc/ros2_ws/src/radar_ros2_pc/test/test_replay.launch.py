"""Recorded-data integration test: 10 REAL powered-hardware scans (docs/evidence/powered_capture_1.json,
copied to test/fixtures) replayed over the production WebSocket protocol -> C++ radar_ws_receiver ->
/scan -> C++ obstacle_monitor -> markers + CSV. Checks that every recorded value reaches ROS 2, the
markers and the CSV unchanged, and that the data is labeled as a replay (never as live hardware)."""

import csv
import glob
import json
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
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray

PORT = 18803
CSV_DIR = tempfile.mkdtemp(prefix="radar_replay_test_")
RECORDING = os.path.join(os.path.dirname(__file__), "fixtures", "recorded_powered_capture_1.json")
with open(RECORDING) as _f:
    RECORDED = {s["scan_id"]: s for s in json.load(_f)["scans"]}


def f32(x):
    return struct.unpack("f", struct.pack("f", x))[0]


@pytest.mark.launch_test
def generate_test_description():
    replay = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="replay_radar_server", name="replay_radar_server", output="screen",
        arguments=["--file", RECORDING, "--port", str(PORT), "--speed", "4", "--start-delay", "2.0"])
    receiver = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="radar_ws_receiver", name="radar_ws_receiver", output="screen",
        parameters=[{"board_host": "127.0.0.1", "board_port": PORT}])
    monitor = launch_ros.actions.Node(
        package="radar_ros2_pc", executable="obstacle_monitor", name="obstacle_monitor", output="screen",
        parameters=[{"csv_output_dir": CSV_DIR}])
    return launch.LaunchDescription([replay, receiver, monitor, launch_testing.actions.ReadyToTest()]), {}


class TestReplay(unittest.TestCase):
    def test_recorded_values_reach_ros_markers_unchanged(self):
        rclpy.init()
        node = rclpy.create_node("replay_test_probe")
        scans, infos, markers = [], [], []
        node.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
        node.create_subscription(DiagnosticArray, "/radar/scan_info", infos.append, 50)
        node.create_subscription(MarkerArray, "/radar/markers", markers.append, 50)
        end = time.monotonic() + 9.0  # 2 s start delay + 10 scans at x4 (~3.3 s) + margin
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()

        # scan_info is Reliable: every recorded scan must arrive, with the recorded raw values.
        info_by_id = {}
        for arr in infos:
            kv = {v.key: v.value for v in arr.status[0].values}
            info_by_id[int(kv["scan_id"])] = (arr, kv)
        self.assertEqual(sorted(info_by_id), sorted(RECORDED))
        for sid, (arr, kv) in info_by_id.items():
            rec = RECORDED[sid]
            self.assertEqual(kv["distance_mm"], ",".join("" if s["distance_mm"] is None else str(s["distance_mm"])
                                                         for s in rec["samples"]))
            self.assertEqual(kv["echo_us"], ",".join(str(s["echo_us"]) for s in rec["samples"]))
            self.assertEqual(kv["failure_reasons"], ",".join(s["failure_reason"] for s in rec["samples"]))
            self.assertEqual(kv["mcu_scan_id"], str(rec["mcu_scan_id"]))
            self.assertTrue(kv["session_id"].startswith("replay-"), kv["session_id"])
            self.assertIn("REPLAY", kv["server"])

        # /scan (Best Effort): each received scan equals the recording, metre conversion only.
        stamp_to_id = {(a.header.stamp.sec, a.header.stamp.nanosec): sid for sid, (a, _) in info_by_id.items()}
        self.assertGreaterEqual(len(scans), 8)
        matched = {}
        for s in scans:
            sid = stamp_to_id[(s.header.stamp.sec, s.header.stamp.nanosec)]
            rec = RECORDED[sid]
            self.assertEqual(len(s.ranges), 11)
            for i, smp in enumerate(rec["samples"]):
                self.assertEqual(s.ranges[i], f32(smp["distance_mm"] / 1000.0), (sid, i))
            matched[(s.header.stamp.sec, s.header.stamp.nanosec)] = s

        # Markers: current points are exactly the recorded samples of that scan, 11 per scan, and every
        # frame is labeled as a replay (in the frame itself, or by the label update sent with the same
        # stamp when /radar/scan_info arrived after /scan).
        def label_of(arr):  # source line = status ids 60..71, one marker per word
            words = sorted((m.id, m.text) for m in arr.markers if m.ns == "status" and 60 <= m.id < 72 and m.action == 0)
            return [" ".join(t for _, t in words)] if words else []

        def label_only(arr):
            return arr.markers and all(m.ns == "status" and 60 <= m.id < 72 for m in arr.markers)

        label_updates = {(a.markers[0].header.stamp.sec, a.markers[0].header.stamp.nanosec)
                         for a in markers if label_only(a) and label_of(a)}
        checked = 0
        for arr in markers:
            cur = [m for m in arr.markers if m.ns == "current_points" and m.action == 0]
            if not cur or (cur[0].header.stamp.sec, cur[0].header.stamp.nanosec) not in matched:
                continue
            s = matched[(cur[0].header.stamp.sec, cur[0].header.stamp.nanosec)]
            self.assertEqual(len(cur[0].points), 11)
            for i, p in enumerate(cur[0].points):
                a = s.angle_min + i * s.angle_increment
                self.assertAlmostEqual(p.x, s.ranges[i] * math.cos(a), places=6)
                self.assertAlmostEqual(p.y, s.ranges[i] * math.sin(a), places=6)
            labels = label_of(arr)
            stamp = (cur[0].header.stamp.sec, cur[0].header.stamp.nanosec)
            self.assertTrue(len(labels) == 1 or stamp in label_updates, f"unlabeled replay frame {stamp}")
            for text in labels:
                self.assertIn("RECORDED REPLAY", text)
            checked += 1
        self.assertLessEqual(len(label_updates), 1, "the label is only resent when it changes")
        self.assertGreaterEqual(checked, 8)


@launch_testing.post_shutdown_test()
class TestReplayCsv(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])

    def test_csv_holds_the_recorded_values(self):
        raw_files = glob.glob(os.path.join(CSV_DIR, "radar_raw_*.csv"))
        self.assertEqual(len(raw_files), 1)
        with open(raw_files[0], newline="") as f:
            rows = [r for r in csv.DictReader(f) if r["scan_id"]]
        self.assertGreaterEqual(len(rows), 8 * 11)
        for r in rows:
            smp = RECORDED[int(r["scan_id"])]["samples"][int(r["sample_index"])]
            self.assertEqual(r["distance_mm"], str(smp["distance_mm"]))
            self.assertEqual(r["valid"], "1")
            self.assertEqual(r["echo_us"], str(smp["echo_us"]))
            self.assertEqual(float(r["angle_deg"]), smp["angle_deg"])
            self.assertTrue(r["session_id"].startswith("replay-"))
