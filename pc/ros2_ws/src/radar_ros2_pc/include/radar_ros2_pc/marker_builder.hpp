// Builds the RViz2 MarkerArray for the radar: threshold arcs, current points, the 10-scan
// fading history, nearest obstacle, approach arrow and a status text block.
#pragma once

#include <string>

#include <builtin_interfaces/msg/duration.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "radar_ros2_pc/obstacle_analysis.hpp"

namespace radar_ros2_pc {

struct MarkerStyle {
  std::string frame_id = "radar_link";
  double lifetime_s = 3.0;     // data markers vanish in RViz if no refresh arrives in time
  double range_max_m = 2.0;
  double fov_min_rad = -1.309;  // -75 deg
  double fov_max_rad = 1.309;   // +75 deg
  double danger_m = 0.5;
  double warning_m = 1.0;
  double point_size_m = 0.06;
};

// Marker namespaces (also used by tests and the RViz config).
namespace ns {
constexpr const char *kZones = "zones";
constexpr const char *kRays = "rays";
constexpr const char *kCurrent = "current_points";
constexpr const char *kHistory = "history";
constexpr const char *kNearest = "nearest";
constexpr const char *kApproach = "approach";
constexpr const char *kStatus = "status";
}  // namespace ns

std_msgs::msg::ColorRGBA risk_color(RiskLevel level, float alpha = 1.0f);

struct StatusInfo {
  std::string connection = "UNKNOWN";
  std::string scan_id;  // empty if unknown
};

visualization_msgs::msg::MarkerArray build_scan_markers(const AnalysisResult &result, const ScanInput &scan,
                                                        const std::deque<HistoryScan> &history,
                                                        const MarkerStyle &style, const StatusInfo &status,
                                                        const builtin_interfaces::msg::Time &stamp);

// Published when data stops: DELETEALL followed by the static zones and a gray "NO DATA" text.
visualization_msgs::msg::MarkerArray build_expired_markers(const MarkerStyle &style, const std::string &reason,
                                                           const builtin_interfaces::msg::Time &stamp);

}  // namespace radar_ros2_pc
