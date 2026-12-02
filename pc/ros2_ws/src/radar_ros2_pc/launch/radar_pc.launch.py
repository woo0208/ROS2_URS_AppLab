"""외부 PC 쪽 프로그램 전체(수신 노드, 분석 노드, RViz2, 필요하면 가상 보드)를 명령 한 번으로 실행합니다.

  ros2 launch radar_ros2_pc radar_pc.launch.py board_host:=192.168.0.194
  ros2 launch radar_ros2_pc radar_pc.launch.py mode:=mock mock_scenario:=demo
  ros2 launch radar_ros2_pc radar_pc.launch.py rviz:=false csv_output_dir:=/tmp/radar

mode:=live   실제 보드 사용: 수신 노드가 ws://board_host:board_port/radar 로 UNO Q 앱에 접속
mode:=mock   가상 보드 사용: 같은 형식으로 말하는 가상 서버를 PC 안(127.0.0.1)에서 띄워 보드를 대신함
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    """실행 옵션을 읽어 어떤 노드를 어떤 설정으로 띄울지 정합니다."""
    share = get_package_share_directory("radar_ros2_pc")
    get = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    mode = get("mode")
    if mode not in ("live", "mock"):
        raise RuntimeError(f"mode must be 'live' or 'mock', got {mode!r}")
    params_file = get("params_file") or os.path.join(share, "config", "radar_pc.yaml")
    mock = mode == "mock"
    host = "127.0.0.1" if mock else get("board_host")
    port = int(get("mock_port") if mock else get("board_port"))

    # 설정 파일(radar_pc.yaml) 값 위에 실행 옵션으로 받은 값을 덮어씀
    receiver_overrides = {"board_port": port}
    if host:
        receiver_overrides["board_host"] = host
    monitor_overrides = {}
    if get("csv_output_dir"):
        monitor_overrides["csv_output_dir"] = get("csv_output_dir")
    if get("csv_enabled"):
        monitor_overrides["csv_enabled"] = get("csv_enabled").lower() in ("1", "true", "yes")

    actions = [LogInfo(msg=f"radar_ros2_pc: mode={mode} stream=ws://{host or '<params board_host>'}:{port}/radar")]
    # 가상 모드면 가상 보드 서버를 먼저 추가
    if mock:
        actions.append(Node(package="radar_ros2_pc", executable="mock_radar_server", name="mock_radar_server",
                            output="screen",
                            arguments=["--host", "127.0.0.1", "--port", str(port), "--scenario", get("mock_scenario"),
                                       "--period", get("mock_period"), "--faults=" + get("mock_faults")]))
    # 수신 노드와 분석 노드는 항상 실행
    actions += [
        Node(package="radar_ros2_pc", executable="radar_ws_receiver", name="radar_ws_receiver", output="screen",
             parameters=[params_file, receiver_overrides]),
        Node(package="radar_ros2_pc", executable="obstacle_monitor", name="obstacle_monitor", output="screen",
             parameters=[params_file, monitor_overrides]),
    ]
    # rviz:=true 면 미리 만들어 둔 화면 설정(radar.rviz)으로 RViz2 실행
    if get("rviz").lower() in ("1", "true", "yes"):
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                            arguments=["-d", os.path.join(share, "rviz", "radar.rviz")]))
    return actions


def generate_launch_description():
    """ros2 launch 가 호출하는 함수. 바꿀 수 있는 실행 옵션과 기본값을 선언합니다."""
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="live", description="live | mock"),
        DeclareLaunchArgument("board_host", default_value="", description="UNO Q IP (empty: value in params file)"),
        DeclareLaunchArgument("board_port", default_value="8765"),
        DeclareLaunchArgument("mock_port", default_value="18765"),
        DeclareLaunchArgument("mock_scenario", default_value="demo"),
        DeclareLaunchArgument("mock_period", default_value="0.8"),
        DeclareLaunchArgument("mock_faults", default_value=""),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("csv_output_dir", default_value=""),
        DeclareLaunchArgument("csv_enabled", default_value=""),
        DeclareLaunchArgument("params_file", default_value=""),
        OpaqueFunction(function=_setup),
    ])
