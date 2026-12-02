cmake_minimum_required(VERSION 3.16)
project(radar_ros2_pc)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)
# Ubuntu 24.04: libboost-dev (Asio/Beast, header-only) + libboost-json-dev.
find_package(Boost 1.74 CONFIG REQUIRED COMPONENTS json)

# ROS-independent analysis + CSV core.
add_library(radar_core STATIC src/obstacle_analysis.cpp src/csv_writer.cpp)
target_include_directories(radar_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(radar_core Threads::Threads)

# ROS-independent receiver core: schema v1 validation (Boost.JSON) and the WebSocket client (Boost.Beast).
add_library(radar_receiver_core STATIC src/scan_schema.cpp src/ws_client.cpp)
target_include_directories(radar_receiver_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(radar_receiver_core Boost::headers Boost::json Threads::Threads)

# rclcpp receiver node (library so that tests can run it in-process).
add_library(radar_receiver STATIC src/scan_conversion.cpp src/radar_ws_receiver.cpp)
target_link_libraries(radar_receiver radar_receiver_core rclcpp::rclcpp tf2_ros::tf2_ros ${rcl_interfaces_TARGETS}
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${diagnostic_msgs_TARGETS} ${geometry_msgs_TARGETS}
  ${builtin_interfaces_TARGETS})

add_library(radar_markers STATIC src/marker_builder.cpp)
target_link_libraries(radar_markers radar_core
  ${visualization_msgs_TARGETS} ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${builtin_interfaces_TARGETS})

add_executable(radar_ws_receiver src/radar_ws_receiver_node.cpp)
target_link_libraries(radar_ws_receiver radar_receiver)

add_executable(obstacle_monitor src/obstacle_monitor_node.cpp)
target_link_libraries(obstacle_monitor radar_markers radar_core rclcpp::rclcpp
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${visualization_msgs_TARGETS} ${diagnostic_msgs_TARGETS})

install(TARGETS radar_ws_receiver obstacle_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

# Python is used only for offline tools: the mock server and the recorded-data replay server.
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/mock_radar_server scripts/replay_radar_server DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  set(RADAR_FIXTURES "${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures")

  ament_add_gtest(test_obstacle_analysis test/test_obstacle_analysis.cpp)
  target_link_libraries(test_obstacle_analysis radar_core)
  ament_add_gtest(test_csv_writer test/test_csv_writer.cpp)
  target_link_libraries(test_csv_writer radar_core)
  ament_add_gtest(test_marker_builder test/test_marker_builder.cpp)
  target_link_libraries(test_marker_builder radar_markers radar_core)

  ament_add_gtest(test_scan_schema test/test_scan_schema.cpp)
  target_link_libraries(test_scan_schema radar_receiver_core)
  target_compile_definitions(test_scan_schema PRIVATE RADAR_FIXTURES="${RADAR_FIXTURES}")
  ament_add_gtest(test_ws_client test/test_ws_client.cpp TIMEOUT 180)
  target_link_libraries(test_ws_client radar_receiver_core)
  ament_add_gtest(test_receiver_node test/test_receiver_node.cpp TIMEOUT 180)
  target_link_libraries(test_receiver_node radar_receiver)
  target_compile_definitions(test_receiver_node PRIVATE RADAR_FIXTURES="${RADAR_FIXTURES}")

  ament_add_pytest_test(test_mock_scenarios test/test_mock_scenarios.py
    PYTHON_EXECUTABLE python3 APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR} TIMEOUT 60)
  ament_add_pytest_test(test_rviz_config test/test_rviz_config.py
    PYTHON_EXECUTABLE python3 APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR} TIMEOUT 60)
  add_launch_test(test/test_pipeline.launch.py TARGET test_pipeline TIMEOUT 120)
  add_launch_test(test/test_reconnect.launch.py TARGET test_reconnect TIMEOUT 120)
  add_launch_test(test/test_replay.launch.py TARGET test_replay TIMEOUT 120)
  add_launch_test(test/test_launch_file.launch.py TARGET test_launch_file TIMEOUT 120)
  add_launch_test(test/test_launch_dds.launch.py TARGET test_launch_dds TIMEOUT 120)
endif()

ament_package()
