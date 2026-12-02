// Entry point of the production WebSocket -> /scan receiver (replaces the former rclpy node).
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "radar_ros2_pc/radar_ws_receiver.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<radar_ros2_pc::RadarWsReceiver>();
    rclcpp::spin(node);
    node->stop();  // join the WebSocket thread while the node still exists
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("radar_ws_receiver"), "%s", e.what());
    code = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return code;
}
