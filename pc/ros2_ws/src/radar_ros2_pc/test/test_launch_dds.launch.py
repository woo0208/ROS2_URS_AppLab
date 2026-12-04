"""radar_pc.launch.py with the default source:=board (what `scripts/run_pc.sh` starts for the live UNO Q):
only the C++ obstacle_monitor runs on the PC, so /scan and radar_link's TF can only come from the board's
radar_node over DDS; the scan timeout is the params-file value for Best Effort over Wi-Fi."""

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
from rcl_interfaces.srv import GetParameters

CSV_DIR = tempfile.mkdtemp(prefix="radar_launch_dds_test_")


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(get_package_share_directory("radar_ros2_pc"), "launch", "radar_pc.launch.py")
    include = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file),
        launch_arguments={"rviz": "false", "csv_output_dir": CSV_DIR}.items())
    return launch.LaunchDescription([include, launch_testing.actions.ReadyToTest()])


class TestBoardSource(unittest.TestCase):
    def test_only_the_analysis_node_runs(self):
        rclpy.init()
        n = rclpy.create_node("launch_dds_probe")
        client = n.create_client(GetParameters, "/obstacle_monitor/get_parameters")
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        future = client.call_async(GetParameters.Request(names=["scan_timeout_s"]))
        rclpy.spin_until_future_complete(n, future, timeout_sec=5.0)
        timeout = future.result().values[0].double_value
        time.sleep(1.0)
        names = set(n.get_node_names())
        scan_publishers = n.get_publishers_info_by_topic("/scan")
        n.destroy_node()
        rclpy.shutdown()
        self.assertIn("obstacle_monitor", names)
        self.assertNotIn("radar_node", names, "no simulated board in source:=board")
        self.assertEqual(scan_publishers, [], "no /scan publisher on the PC")
        self.assertEqual(timeout, 4.5)


@launch_testing.post_shutdown_test()
class TestBoardSourceShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 130, 143])
