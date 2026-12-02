"""통합 시험 (C단계): 가상 보드 -> 수신 노드 -> /scan -> 분석 노드 -> 마커 + 경고 + CSV 전체 흐름.
필수 시험 14, 21, 23, 24번과 수신 쪽 5~8, 17번을 확인합니다."""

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
from diagnostic_msgs.msg import DiagnosticArray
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

    def test_end_to_end(self):
        scans, markers, risks, approaches, alerts, conn, diags = self.collect(12.0)

        # 23. 발행/구독 통합: /scan 이 실제와 같은 각도 구성으로 도착하는지
        self.assertGreater(len(scans), 10, "no /scan received from receiver")
        s = scans[-1]
        self.assertEqual(s.header.frame_id, "radar_link")
        self.assertEqual(len(s.ranges), 11)
        self.assertAlmostEqual(s.angle_min, math.radians(-75), places=4)
        self.assertAlmostEqual(s.angle_increment, math.radians(15), places=4)
        self.assertIn("CONNECTED", conn)

        # 24. 화면 표시용 마커 토픽이 발행되는지
        self.assertGreater(len(markers), 5)
        namespaces = {m.ns for arr in markers for m in arr.markers}
        for ns in ("zones", "rays", "current_points", "history", "nearest", "status"):
            self.assertIn(ns, namespaces)

        # 14. 전체 흐름을 거쳐 접근이 감지되고, 위험도가 DANGER까지 올라가는지
        self.assertIn("APPROACHING", approaches)
        self.assertIn("DANGER", risks)
        self.assertTrue(any(st.values for a in alerts for st in a.status))

        # 가상 보드가 주입한 고장이 수신 노드에서 거부(5, 7, 17번)되거나 정상 처리(6, 8번)됐는지
        rejected = {}
        for d in diags:
            for st in d.status:
                if st.name == "radar/ws_receiver":
                    for kv in st.values:
                        if kv.key == "rejected":
                            rejected = kv.value
        self.assertIn("sample_count", rejected)
        self.assertIn("duplicate_scan_id", rejected)
        self.assertIn("angle_mismatch", rejected)


@launch_testing.post_shutdown_test()
class TestCsvAfterShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])

    # 21. CSV 출력 확인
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
        # 원본과 요약 파일이 같은 스캔들을 가리키는지
        self.assertEqual({r["scan_id"] for r in raw if r["scan_id"]}, {r["scan_id"] for r in scan_rows})
        for r in raw:
            if r["valid"] == "1":
                self.assertTrue(20 <= int(r["distance_mm"]) <= 2000)
                self.assertEqual(r["failure_reason"], "")
            else:
                self.assertEqual(r["distance_mm"], "")  # 무효 거리는 절대 0이 아니라 빈 칸
                self.assertNotEqual(r["failure_reason"], "")
        self.assertIn("missing", {r["failure_reason"] for r in raw})       # 불완전 스캔도 기록됐는지
        self.assertTrue(any(r["approach_status"] == "APPROACHING" for r in summary))
        for r in scan_rows:
            if r["valid_count"] == "0":
                self.assertEqual(r["minimum_distance_m"], "")
            else:
                self.assertGreater(float(r["minimum_distance_m"]), 0.0)
        ids = [int(r["scan_id"]) for r in scan_rows]
        self.assertEqual(ids, sorted(ids))
        self.assertEqual(len(ids), len(set(ids)), "duplicate scan ids logged")
