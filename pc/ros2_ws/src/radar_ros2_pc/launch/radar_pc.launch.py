"""Start the whole external-PC pipeline with one command.

  ros2 launch radar_ros2_pc radar_pc.launch.py board_host:=192.168.0.194
  ros2 launch radar_ros2_pc radar_pc.launch.py mode:=mock mock_scenario:=demo
  ros2 launch radar_ros2_pc radar_pc.launch.py mode:=replay replay_file:=/path/powered_capture_2_long.json
  ros2 launch radar_ros2_pc radar_pc.launch.py mode:=dds
  ros2 launch radar_ros2_pc radar_pc.launch.py rviz:=false csv_output_dir:=/tmp/radar

mode:=live    the C++ receiver connects to the UNO Q App at ws://board_host:board_port/radar
mode:=mock    a local mock server (same protocol, synthetic scans) replaces the board
mode:=replay  a local server replays RECORDED board scans (same protocol, labeled as replay)
mode:=dds     no receiver: the board's C++ radar_node publishes /scan (+ scan_info, link status,
              /tf_static radar_base -> radar_link) over Wi-Fi/DDS; the PC runs the analysis and RViz2.
              The DDS environment (domain, SUBNET discovery, static peers) comes from scripts/run_pc.sh.
All production nodes are C++/rclcpp; this file is configuration.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _truthy(text):
    return text.lower() in ("1", "true", "yes")


def _setup(context):
    share = get_package_share_directory("radar_ros2_pc")
    get = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    mode = get("mode")
    if mode not in ("live", "mock", "replay", "dds"):
        raise RuntimeError(f"mode must be 'live', 'mock', 'replay' or 'dds', got {mode!r}")
    params_file = get("params_file") or os.path.join(share, "config", "radar_pc.yaml")
    local = mode in ("mock", "replay")
    host = "127.0.0.1" if local else get("board_host")
    port = int(get("mock_port") if local else get("board_port"))

    # The receiver also publishes the identity static TF <tf_parent_frame> -> radar_link, so that
    # RViz2's Fixed Frame exists (no "Global Status: Warn"). '' disables it.
    receiver_overrides = {"board_port": port, "tf_parent_frame": get("tf_parent_frame")}
    if host:
        receiver_overrides["board_host"] = host
    monitor_overrides = {}
    if get("csv_output_dir"):
        monitor_overrides["csv_output_dir"] = get("csv_output_dir")
    if get("csv_enabled"):
        monitor_overrides["csv_enabled"] = _truthy(get("csv_enabled"))

    if mode == "dds":
        # Best Effort over Wi-Fi: allow one lost scan (~1.3 s) more before expiring the view.
        monitor_overrides["scan_timeout_s"] = float(get("dds_scan_timeout_s"))
        actions = [LogInfo(msg="radar_ros2_pc: mode=dds, /scan from the board's radar_node over DDS "
                               f"(ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}, "
                               f"discovery {os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', 'default')}, "
                               f"static peers '{os.environ.get('ROS_STATIC_PEERS', '')}')"),
                   Node(package="radar_ros2_pc", executable="obstacle_monitor", name="obstacle_monitor",
                        output="screen", parameters=[params_file, monitor_overrides])]
        if _truthy(get("rviz")):
            actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                                arguments=["-d", os.path.join(share, "rviz", "radar.rviz")]))
        return actions

    actions = [LogInfo(msg=f"radar_ros2_pc: mode={mode} stream=ws://{host or '<params board_host>'}:{port}/radar")]
    if mode == "mock":
        actions.append(Node(package="radar_ros2_pc", executable="mock_radar_server", name="mock_radar_server",
                            output="screen",
                            arguments=["--host", "127.0.0.1", "--port", str(port), "--scenario", get("mock_scenario"),
                                       "--period", get("mock_period"), "--faults=" + get("mock_faults")]))
    elif mode == "replay":
        replay_file = get("replay_file")
        if not replay_file:
            raise RuntimeError("mode:=replay needs replay_file:=<capture.json>")
        args = ["--host", "127.0.0.1", "--port", str(port), "--file", os.path.abspath(replay_file),
                "--speed", get("replay_speed")]
        if _truthy(get("replay_loop")):
            args.append("--loop")
        actions.append(Node(package="radar_ros2_pc", executable="replay_radar_server", name="replay_radar_server",
                            output="screen", arguments=args))
    actions += [
        Node(package="radar_ros2_pc", executable="radar_ws_receiver", name="radar_ws_receiver", output="screen",
             parameters=[params_file, receiver_overrides]),
        Node(package="radar_ros2_pc", executable="obstacle_monitor", name="obstacle_monitor", output="screen",
             parameters=[params_file, monitor_overrides]),
    ]
    if _truthy(get("rviz")):
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                            arguments=["-d", os.path.join(share, "rviz", "radar.rviz")]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="live", description="live | mock | replay | dds"),
        DeclareLaunchArgument("dds_scan_timeout_s", default_value="4.5",
                              description="mode:=dds only: no /scan for this long -> NO DATA"),
        DeclareLaunchArgument("board_host", default_value="", description="UNO Q IP (empty: value in params file)"),
        DeclareLaunchArgument("board_port", default_value="8765"),
        DeclareLaunchArgument("mock_port", default_value="18765", description="local port for mock/replay"),
        DeclareLaunchArgument("mock_scenario", default_value="demo"),
        DeclareLaunchArgument("mock_period", default_value="0.8"),
        DeclareLaunchArgument("mock_faults", default_value=""),
        DeclareLaunchArgument("replay_file", default_value="", description="recorded capture JSON"),
        DeclareLaunchArgument("replay_speed", default_value="1.0", description="0.1 .. 20"),
        DeclareLaunchArgument("replay_loop", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("tf_parent_frame", default_value="base_link",
                              description="parent of the identity static TF to radar_link ('' = no TF)"),
        DeclareLaunchArgument("csv_output_dir", default_value=""),
        DeclareLaunchArgument("csv_enabled", default_value=""),
        DeclareLaunchArgument("params_file", default_value=""),
        OpaqueFunction(function=_setup),
    ])
