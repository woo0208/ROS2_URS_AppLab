cmake_minimum_required(VERSION 3.16)
project(ultrasonic_radar LANGUAGES CXX)

# Board-side ROS 2 Jazzy /scan publisher, reused from PROJECT01 (ROS2_URS). It reads the MCU through
# the Arduino Router socket with PROJECT01's URS RPC; the wire protocol (urs_protocol.hpp) and the
# MCU compatibility layer (urs_rpc.hpp) live in the App's sketch/ folder.
set(REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../..")
set(PROTOCOL_DIR "${REPOSITORY_ROOT}/sketch")
set(TEST_DIR "${CMAKE_CURRENT_SOURCE_DIR}/test")
option(BUILD_TESTING "Build the radar tests" OFF)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_path(MSGPACK_INCLUDE_DIR msgpack.hpp REQUIRED)

add_library(radar_core STATIC src/scan_data.cpp src/router_client.cpp)
target_compile_features(radar_core PUBLIC cxx_std_17)
target_compile_options(radar_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(radar_core PUBLIC src "${PROTOCOL_DIR}")
target_include_directories(radar_core SYSTEM PUBLIC "${MSGPACK_INCLUDE_DIR}")

add_executable(radar_node src/radar_node.cpp)
target_compile_options(radar_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(radar_node radar_core)
ament_target_dependencies(radar_node diagnostic_msgs geometry_msgs rclcpp sensor_msgs std_msgs tf2_ros)
# Simulated MCU behind a Router socket: the PC's --mock/--replay and the tests run the real radar_node
# against the firmware's own urs_rpc.hpp, fed from recorded or synthetic scans (sim/*.urs.txt).
add_executable(mcu_sim src/mcu_sim.cpp)
target_compile_options(mcu_sim PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(mcu_sim PRIVATE radar_core)
# Survey-mode experiment: the same simulated MCU serving 3 deg steps (51 samples), like the survey sketch.
add_executable(mcu_sim_survey src/mcu_sim.cpp)
target_compile_definitions(mcu_sim_survey PRIVATE RADAR_STEP_DEG=3)
target_compile_options(mcu_sim_survey PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(mcu_sim_survey PRIVATE radar_core)
install(TARGETS radar_node mcu_sim mcu_sim_survey DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY sim DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  find_package(laser_geometry REQUIRED)
  # PROJECT01 tests (unchanged behaviour): scan assembly, mock and PROJECT01-firmware Router path.
  add_executable(test_scan "${TEST_DIR}/test_scan.cpp")
  target_link_libraries(test_scan PRIVATE radar_core)
  add_test(NAME radar_unit COMMAND test_scan)

  add_executable(fake_router "${TEST_DIR}/fake_router.cpp")
  target_compile_options(fake_router PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(fake_router PRIVATE radar_core)

  add_executable(check_scan "${TEST_DIR}/check_scan.cpp")
  target_link_libraries(check_scan radar_core)
  ament_target_dependencies(check_scan rclcpp sensor_msgs laser_geometry)
  add_test(NAME radar_mock_pipeline
    COMMAND bash "${TEST_DIR}/test_pipeline.sh"
      "$<TARGET_FILE:radar_node>" "$<TARGET_FILE:check_scan>" "$<TARGET_FILE:fake_router>")

  # PROJECT02 firmware compatibility: the MCU layer judged by PROJECT01's own Scan validation, and
  # radar_node against the simulated PROJECT02 MCU (mcu_sim) replaying recorded UNO Q scans.
  add_executable(test_urs_rpc "${TEST_DIR}/test_urs_rpc.cpp")
  target_compile_options(test_urs_rpc PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(test_urs_rpc PRIVATE radar_core)
  add_test(NAME urs_rpc_unit COMMAND test_urs_rpc)

  add_executable(check_urs_replay "${TEST_DIR}/check_urs_replay.cpp")
  target_compile_options(check_urs_replay PRIVATE -Wall -Wextra -Wpedantic)
  ament_target_dependencies(check_urs_replay diagnostic_msgs rclcpp sensor_msgs std_msgs)
  add_test(NAME urs_replay_pipeline
    COMMAND bash "${TEST_DIR}/test_urs_pipeline.sh" "$<TARGET_FILE:radar_node>" "$<TARGET_FILE:mcu_sim>"
      "$<TARGET_FILE:check_urs_replay>" "${CMAKE_CURRENT_SOURCE_DIR}/sim/recorded_capture2.urs.txt")
  set_tests_properties(radar_mock_pipeline urs_replay_pipeline PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
endif()

ament_package()
