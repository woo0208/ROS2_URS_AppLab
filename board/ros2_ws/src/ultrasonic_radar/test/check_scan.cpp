#include "scan_data.hpp"

#include <laser_geometry/laser_geometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>

// 실제 Jazzy DDS 구독으로 LaserScan 필드를 확인하고 RViz2가 쓰는 투영 라이브러리를 검사한다.
int main(int argc, char ** argv) {
  using namespace std::chrono_literals;
  using sensor_msgs::msg::LaserScan;
  rclcpp::init(argc, argv);
  try {
    int received = 0;
    rclcpp::Time last_stamp(0, 0, RCL_ROS_TIME);
    auto node = std::make_shared<rclcpp::Node>("radar_scan_check");
    auto subscription = node->create_subscription<LaserScan>(
        "/scan", rclcpp::SensorDataQoS(), [&](const LaserScan & scan) {
          auto near = [](float a, float b) { return std::abs(a - b) < 0.0001f; };
          const rclcpp::Time stamp(scan.header.stamp);
          if (scan.header.frame_id != "radar_link" || stamp <= last_stamp ||
              scan.ranges.size() != 13 || !near(scan.angle_min, radar::radians(-60)) ||
              !near(scan.angle_max, radar::radians(60)) ||
              !near(scan.angle_increment, radar::radians(10)) || !near(scan.scan_time, 1.5f) ||
              !near(scan.time_increment, 0.085f) || !near(scan.range_min, 0.02f) ||
              !near(scan.range_max, 2.0f) || !near(scan.ranges[6], 0.5f) ||
              !std::isnan(scan.ranges[1]) || !std::isnan(scan.ranges[11])) {
            throw std::runtime_error("unexpected LaserScan fields");
          }
          laser_geometry::LaserProjection projector;
          sensor_msgs::msg::PointCloud2 points;
          projector.projectLaser(scan, points);
          if (points.width != 11) {
            throw std::runtime_error("LaserScan projection did not omit the two NaN slots");
          }
          auto at_limit = scan;
          at_limit.ranges[0] = at_limit.range_max;
          projector.projectLaser(at_limit, points);
          if (points.width != 10) {
            throw std::runtime_error("unexpected Jazzy projection at range_max");
          }
          last_stamp = stamp;
          ++received;
        });
    const auto deadline = std::chrono::steady_clock::now() + 12s;
    while (received < 2 && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(20ms);
    }
    if (received < 2) {
      throw std::runtime_error("/scan subscriber timed out");
    }
    std::cout << "two /scan messages: 13 slots and 11 projected points each\n";
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
