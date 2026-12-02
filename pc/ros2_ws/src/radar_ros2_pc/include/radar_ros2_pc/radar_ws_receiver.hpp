// radar_ws_receiver: rclcpp node that connects to ws://<board_host>:<board_port><board_path>,
// validates every message (schema v1) and publishes
//   /scan                     sensor_msgs/LaserScan            SensorDataQoS (Best Effort), frame radar_link
//   /radar/scan_info          diagnostic_msgs/DiagnosticArray  Reliable, depth 50 (published first, same stamp)
//   /radar/connection_status  std_msgs/String                  Reliable + Transient Local, depth 1
//   /diagnostics              diagnostic_msgs/DiagnosticArray  1 Hz receiver health (default QoS)
//   /tf_static                identity <tf_parent_frame> -> radar_link, only if tf_parent_frame is set
// Network I/O and validation run on the RadarWsClient thread; rclcpp publishers are thread-safe,
// and the counters shared with the diagnostics timer are guarded by a mutex.
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <boost/json/value.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

#include "radar_ros2_pc/scan_schema.hpp"
#include "radar_ros2_pc/ws_client.hpp"

namespace radar_ros2_pc {

class RadarWsReceiver : public rclcpp::Node {
public:
  explicit RadarWsReceiver(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~RadarWsReceiver() override;

  // Stops the WebSocket thread (close frame, then join). Call before rclcpp::shutdown(); idempotent.
  void stop();
  const std::string &uri() const { return uri_; }

private:
  struct Counters {
    uint64_t messages = 0;
    uint64_t scans_published = 0;
    uint64_t heartbeats = 0;
    uint64_t out_of_order_reordered = 0;
    uint64_t incomplete = 0;
    std::vector<std::pair<std::string, uint64_t>> rejected;  // insertion order, like the Python dict
  };

  // I/O thread
  void on_state(ConnectionState state);
  void on_message(std::string &&text);
  void on_event(ClientEvent event, const std::string &detail);
  void handle_scan(const boost::json::value &message);
  void handle_hello(const boost::json::value &message);
  void handle_heartbeat(const boost::json::value &message);
  void reject(const std::string &reason, const std::string &detail);
  // executor thread
  void publish_diagnostics();

  template <typename PublisherT, typename MessageT>
  void safe_publish(const PublisherT &publisher, const MessageT &message);

  double declare_number(const std::string &name, double default_value);
  int64_t declare_integer(const std::string &name, int64_t default_value);

  std::string frame_id_;
  double range_min_m_ = 0.02;
  double range_max_m_ = 2.0;
  WsClientOptions client_options_;
  std::string uri_;
  ScanValidator validator_;  // I/O thread only

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr info_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr conn_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_;
  rclcpp::Clock::SharedPtr steady_clock_;  // log throttling, immune to ROS time jumps

  mutable std::mutex mutex_;  // guards everything below
  std::string state_;
  Counters counters_;
  std::optional<std::chrono::steady_clock::time_point> last_message_at_;
  boost::json::value heartbeat_mcu_alive_;
  boost::json::value heartbeat_last_valid_count_;
  std::string hello_server_;
  std::string hello_session_;
  std::string hello_compatible_;  // "", "true" or "false"
  std::chrono::steady_clock::time_point last_stats_log_;

  std::unique_ptr<RadarWsClient> client_;  // last: destroyed (and joined) first
};

}  // namespace radar_ros2_pc
