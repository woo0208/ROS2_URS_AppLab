"""One-command interface: the package's own radar_pc.launch.py (what scripts/run_pc.sh starts) in
mode:=mock without RViz. Checks that it starts the C++ receiver and monitor, that /scan, markers
and the static TF for radar_link appear, and that everything shuts down cleanly."""

import glob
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
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

CSV_DIR = tempfile.mkdtemp(prefix="radar_launch_test_")


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(get_package_share_directory("radar_ros2_pc"), "launch", "radar_pc.launch.py")
    include = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file),
        launch_arguments={"mode": "mock", "rviz": "false", "mock_port": "18804", "mock_period": "0.3",
                          "csv_output_dir": CSV_DIR}.items())
    return launch.LaunchDescription([include, launch_testing.actions.ReadyToTest()])


class TestLaunchFile(unittest.TestCase):
    def test_pipeline_and_static_tf(self):
        rclpy.init()
        node = rclpy.create_node("launch_file_probe")
        scans, markers, tf = [], [], []
        node.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
        node.create_subscription(MarkerArray, "/radar/markers", markers.append, 10)
        node.create_subscription(TFMessage, "/tf_static", tf.append,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        end = time.monotonic() + 10.0
        while time.monotonic() < end and not (len(scans) > 5 and markers and tf):
            rclpy.spin_once(node, timeout_sec=0.1)
        names = set(node.get_node_names())
        node.destroy_node()
        rclpy.shutdown()

        self.assertGreater(len(scans), 5)
        self.assertEqual(scans[-1].header.frame_id, "radar_link")
        self.assertTrue(markers)
        self.assertTrue(tf, "no /tf_static")
        t = tf[0].transforms[0]
        self.assertEqual((t.header.frame_id, t.child_frame_id), ("base_link", "radar_link"))
        self.assertEqual((t.transform.translation.x, t.transform.translation.y, t.transform.rotation.w),
                         (0.0, 0.0, 1.0))  # identity: radar_link coordinates unchanged
        # ROS 2 nodes of the graph (the mock server is a plain WebSocket process, not a ROS node).
        for n in ("radar_ws_receiver", "obstacle_monitor"):
            self.assertIn(n, names)


@launch_testing.post_shutdown_test()
class TestLaunchFileShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])

    def test_csv_created(self):
        self.assertEqual(len(glob.glob(os.path.join(CSV_DIR, "radar_raw_*.csv"))), 1)
