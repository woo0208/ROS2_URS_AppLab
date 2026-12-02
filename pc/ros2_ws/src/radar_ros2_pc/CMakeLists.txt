cmake_minimum_required(VERSION 3.16)
project(radar_ros2_pc)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Threads REQUIRED)

# ROS 없이 쓸 수 있는 분석 + CSV 핵심 부품(radar_core), 그리고 ROS 마커 메시지를 만드는 부품(radar_markers).
# 이렇게 나눠 두면 분석 로직을 ROS 없이 단위 시험할 수 있습니다.
add_library(radar_core STATIC src/obstacle_analysis.cpp src/csv_writer.cpp)
target_include_directories(radar_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(radar_core Threads::Threads)

add_library(radar_markers STATIC src/marker_builder.cpp)
target_link_libraries(radar_markers radar_core
  ${visualization_msgs_TARGETS} ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${builtin_interfaces_TARGETS})

add_executable(obstacle_monitor src/obstacle_monitor_node.cpp)
target_link_libraries(obstacle_monitor radar_markers radar_core rclcpp::rclcpp
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${visualization_msgs_TARGETS} ${diagnostic_msgs_TARGETS})

install(TARGETS obstacle_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/radar_ws_receiver scripts/mock_radar_server DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(test_obstacle_analysis test/test_obstacle_analysis.cpp)
  target_link_libraries(test_obstacle_analysis radar_core)
  ament_add_gtest(test_csv_writer test/test_csv_writer.cpp)
  target_link_libraries(test_csv_writer radar_core)
  ament_add_gtest(test_marker_builder test/test_marker_builder.cpp)
  target_link_libraries(test_marker_builder radar_markers radar_core)

  ament_add_pytest_test(test_scan_schema test/test_scan_schema.py
    PYTHON_EXECUTABLE python3 APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR} TIMEOUT 60)
  add_launch_test(test/test_pipeline.launch.py TARGET test_pipeline TIMEOUT 120)
  add_launch_test(test/test_reconnect.launch.py TARGET test_reconnect TIMEOUT 120)
endif()

ament_package()
