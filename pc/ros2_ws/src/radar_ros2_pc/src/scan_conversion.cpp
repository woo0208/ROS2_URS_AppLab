#include "radar_ros2_pc/scan_conversion.hpp"

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>

namespace radar_ros2_pc {

sensor_msgs::msg::LaserScan to_laser_scan(const ValidatedScan &scan, const std::string &frame_id,
                                          double range_min_m, double range_max_m,
                                          const builtin_interfaces::msg::Time &stamp) {
  sensor_msgs::msg::LaserScan ls;
  ls.header.stamp = stamp;
  ls.header.frame_id = frame_id;
  ls.angle_min = static_cast<float>(scan.angle_min_rad);
  ls.angle_max = static_cast<float>(scan.angle_max_rad);
  ls.angle_increment = static_cast<float>(scan.angle_increment_rad);
  ls.time_increment = static_cast<float>(scan.time_increment_s);
  ls.scan_time = static_cast<float>(scan.scan_time_s);
  ls.range_min = static_cast<float>(range_min_m);
  ls.range_max = static_cast<float>(range_max_m);
  ls.ranges.reserve(scan.ranges.size());
  for (double r : scan.ranges) ls.ranges.push_back(static_cast<float>(r));
  return ls;
}

diagnostic_msgs::msg::DiagnosticArray to_scan_info(const ValidatedScan &scan, const std::string &frame_id,
                                                   const builtin_interfaces::msg::Time &stamp,
                                                   const std::string &server) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  diagnostic_msgs::msg::DiagnosticArray info;
  info.header.stamp = stamp;
  info.header.frame_id = frame_id;
  DiagnosticStatus status;
  status.level = scan.complete ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
  status.name = "radar/scan";
  status.hardware_id = "uno-q-hc-sr04";
  status.message = scan.complete ? "complete" : "incomplete";
  for (auto &[key, value] : scan_info_values(scan)) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    status.values.push_back(std::move(kv));
  }
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = "server";
  kv.value = server;
  status.values.push_back(std::move(kv));
  info.status.push_back(std::move(status));
  return info;
}

}  // namespace radar_ros2_pc
