"""Start the external-PC side with one command (scripts/run_pc.sh wraps it).

  ros2 launch radar_ros2_pc radar_pc.launch.py                       # live: /scan from the UNO Q over DDS
  ros2 launch radar_ros2_pc radar_pc.launch.py source:=mock          # synthetic demo, no hardware
  ros2 launch radar_ros2_pc radar_pc.launch.py source:=replay replay_file:=/path/capture.urs.txt
  ros2 launch radar_ros2_pc radar_pc.launch.py rviz:=false csv_output_dir:=/tmp/radar
  ros2 launch radar_ros2_pc radar_pc.launch.py survey:=true [source:=mock]   # 3 deg survey experiment

survey:=true    the board runs the 3 deg survey sketch: ~4.7 s per sweep, so scan_timeout_s defaults to
                12 s and markers stay 10 s; with source:=mock|replay the simulated MCU serves 51 samples
                (mcu_sim_survey, demo sim/survey_demo.urs.txt). See docs/SURVEY_EXPERIMENT.md.

source:=board   only the analysis runs here: the board's C++ radar_node publishes /scan, /radar/scan_info,
                /radar/connection_status and /tf_static (radar_base -> radar_link) over Wi-Fi/DDS.
                The DDS environment (domain, SUBNET discovery, static peers) comes from scripts/run_pc.sh.
source:=mock    the same board radar_node runs on this PC against a simulated MCU (ultrasonic_radar
source:=replay  mcu_sim, the firmware's own URS RPC code) fed with the synthetic demo or with RECORDED
                UNO Q scans. Data take the same DDS topics and are labeled MOCK DATA / RECORDED REPLAY.
All nodes are C++/rclcpp; this file is configuration.
"""

import os
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SOURCES = ("board", "mock", "replay")


def _truthy(text):
    return text.lower() in ("1", "true", "yes")


def _simulated_board(get, source):
    """mcu_sim (simulated MCU behind a Router socket) + the board's radar_node, both on this PC."""
    board_share = get_package_share_directory("ultrasonic_radar")
    survey = _truthy(get("survey"))
    if source == "mock":
        demo = "survey_demo.urs.txt" if survey else "demo.urs.txt"
        data, speed, loop = os.path.join(board_share, "sim", demo), get("mock_speed"), True
    else:
        data = get("replay_file")
        if not data:
            raise RuntimeError("source:=replay needs replay_file:=<scans.urs.txt> "
                               "(convert a capture JSON with scripts/capture_to_urs.py, or use run_pc.sh --replay)")
        data, speed, loop = os.path.abspath(data), get("replay_speed"), _truthy(get("replay_loop"))
        if not os.path.isfile(data):
            raise RuntimeError(f"replay_file not found: {data}")
    socket = os.path.join(tempfile.mkdtemp(prefix="radar_mcu_sim_"), "router.sock")
    mcu_sim = os.path.join(get_package_prefix("ultrasonic_radar"), "lib", "ultrasonic_radar",
                           "mcu_sim_survey" if survey else "mcu_sim")
    cmd = [mcu_sim, socket, "--urs", data, "--speed", speed] + (["--loop"] if loop else [])
    return [
        LogInfo(msg=f"radar_ros2_pc: source={source}: simulated MCU ({os.path.basename(data)}, x{speed}"
                    f"{', loop' if loop else ''}) -> board radar_node -> DDS. NOT the live sensor."),
        ExecuteProcess(cmd=cmd, name="mcu_sim", output="screen"),
        # The socket exists a few ms after mcu_sim starts; radar_node would otherwise log one retry.
        TimerAction(period=0.5, actions=[Node(
            package="ultrasonic_radar", executable="radar_node", name="radar_node", output="screen",
            parameters=[{"router_socket": socket, "source": source.upper()}])]),
    ]


def _setup(context):
    """실행 옵션을 읽어 어떤 노드를 어떤 설정으로 띄울지 정합니다."""
    share = get_package_share_directory("radar_ros2_pc")
    get = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    source = get("source")
    if source not in SOURCES:
        raise RuntimeError(f"source must be one of {', '.join(SOURCES)}; got {source!r}")
    params_file = get("params_file") or os.path.join(share, "config", "radar_pc.yaml")
    overrides = {}
    if get("csv_output_dir"):
        overrides["csv_output_dir"] = get("csv_output_dir")
    if get("csv_enabled"):
        overrides["csv_enabled"] = _truthy(get("csv_enabled"))
    if get("scan_timeout_s"):
        overrides["scan_timeout_s"] = float(get("scan_timeout_s"))
    elif _truthy(get("survey")):
        overrides["scan_timeout_s"] = 12.0  # survey sweeps take ~4.7 s; tolerate one lost sweep
    if _truthy(get("survey")):
        # The default 3 s marker lifetime is shorter than one survey sweep: the dots would blink out for
        # ~1.7 s of every 4.7 s (seen live 2026-12-07). The scan timeout still clears them if data stop.
        overrides["marker_lifetime_s"] = 10.0

    if source == "board":
        actions = [LogInfo(msg="radar_ros2_pc: source=board, /scan from the UNO Q radar_node over DDS "
                               f"(ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}, "
                               f"discovery {os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', 'default')}, "
                               f"static peers '{os.environ.get('ROS_STATIC_PEERS', '')}')")]
    else:
        actions = _simulated_board(get, source)
    actions.append(Node(package="radar_ros2_pc", executable="obstacle_monitor", name="obstacle_monitor",
                        output="screen", parameters=[params_file, overrides]))
    if _truthy(get("rviz")):
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                            arguments=["-d", os.path.join(share, "rviz", "radar.rviz")]))
    return actions


def generate_launch_description():
    """ros2 launch 가 호출하는 함수. 바꿀 수 있는 실행 옵션과 기본값을 선언합니다."""
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="board", description="board | mock | replay"),
        DeclareLaunchArgument("mock_speed", default_value="1.0", description="demo playback speed (0.1 .. 50)"),
        DeclareLaunchArgument("replay_file", default_value="", description="recorded scans, .urs.txt"),
        DeclareLaunchArgument("replay_speed", default_value="1.0", description="0.1 .. 50"),
        DeclareLaunchArgument("replay_loop", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("csv_output_dir", default_value=""),
        DeclareLaunchArgument("csv_enabled", default_value=""),
        DeclareLaunchArgument("scan_timeout_s", default_value="",
                              description="empty: params file (4.5 s), or 12 s with survey:=true"),
        DeclareLaunchArgument("survey", default_value="false",
                              description="experiment: 3 deg survey sketch (51 samples, ~4.7 s per sweep)"),
        DeclareLaunchArgument("params_file", default_value=""),
        OpaqueFunction(function=_setup),
    ])
