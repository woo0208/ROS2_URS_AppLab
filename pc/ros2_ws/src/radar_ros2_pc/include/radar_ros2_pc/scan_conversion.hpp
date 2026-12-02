// ValidatedScan -> ROS 2 messages: sensor_msgs/LaserScan for /scan and the per-scan metadata
// DiagnosticArray for /radar/scan_info (same stamp, so obstacle_monitor can join them for CSV).
#pragma once

#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "radar_ros2_pc/scan_schema.hpp"

namespace radar_ros2_pc {

// Index 0 = angle_min (-75 deg), index 10 = angle_max (+75 deg). Ranges are copied 1:1, never
// interpolated; invalid slots keep their REP 117 encoding (+inf / -inf / NaN).
sensor_msgs::msg::LaserScan to_laser_scan(const ValidatedScan &scan, const std::string &frame_id,
                                          double range_min_m, double range_max_m,
                                          const builtin_interfaces::msg::Time &stamp);

// `server` (the hello's server string) is appended as an extra key so consumers can tell mock or
// replayed data from the real board; all original keys keep their order and format.
diagnostic_msgs::msg::DiagnosticArray to_scan_info(const ValidatedScan &scan, const std::string &frame_id,
                                                   const builtin_interfaces::msg::Time &stamp,
                                                   const std::string &server);

}  // namespace radar_ros2_pc
