// Builds the RViz2 MarkerArray for the radar. Design rule: the only data-bearing markers are the
// current scan points and the history points, placed exactly at measured (range, angle) pairs of
// valid samples. Everything else is a visual aid (guides, nearest ring, approach arrow, status
// text) and never adds, moves or interpolates a measurement.
#pragma once

#include <cstddef>
#include <deque>
#include <string>

#include <builtin_interfaces/msg/duration.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "radar_ros2_pc/obstacle_analysis.hpp"

namespace radar_ros2_pc {

// 마커 모양 설정 (좌표계 이름, 크기, 경계값 등)
struct MarkerStyle {
  std::string frame_id = "radar_link";
  double lifetime_s = 3.0;  // data markers vanish in RViz if no refresh arrives in time
  double range_max_m = 2.0;
  double fov_min_rad = -1.3089969389957472;  // -75 deg
  double fov_max_rad = 1.3089969389957472;   // +75 deg
  std::size_t sample_count = 11;             // measurement directions (direction ticks)
  double danger_m = 0.5;
  double warning_m = 1.0;
  double point_size_m = 0.05;           // current scan point diameter
  double history_point_size_m = 0.032;  // newest history scan; older scans shrink slightly
  double nearest_ring_diameter_m = 0.08;
  std::size_t history_size = 10;  // scan cycles shown, including the current one
  bool show_rays = false;         // diagnostic: thin faint segments sensor -> each valid point
  std::string source_label;       // e.g. "MOCK DATA"; empty for the live board
};

// 마커 묶음 이름 (시험 코드와 RViz 설정에서도 같은 이름을 씀).
namespace ns {
constexpr const char *kGuides = "guides";             // static: range arcs, FOV edges, ticks, labels, sensor
constexpr const char *kCurrent = "current_points";    // data: valid samples of the current scan
constexpr const char *kHistory = "history";           // data: previous scans, ids 1..history_size-1 (age)
constexpr const char *kNearest = "nearest";           // aid: ring around the nearest valid sample
constexpr const char *kApproach = "approach";         // aid: arrow at the rim for an APPROACHING direction
constexpr const char *kStatus = "status";             // aid: status lines, one marker per word (status_id)
constexpr const char *kRays = "rays";                 // diagnostic only (show_rays)
}  // namespace ns

// RViz2 draws every ' ' of a text marker with a fixed width set at the default text height
// (about 0.5 m, whatever scale.z is), which scatters multi-word lines across the view. Status
// lines are therefore laid out word by word: line L uses ids [first, first + capacity) of ns
// "status"; unused ids are always sent as DELETE, so no stale word can remain.
namespace status_id {
constexpr int kRisk = 0;      // "DANGER  0.42 m @ +15 deg"
constexpr int kRiskWords = 12;
constexpr int kDetail = 20;   // "approach ... | valid 10/11 | link CONNECTED"
constexpr int kDetailWords = 32;
constexpr int kSource = 60;   // "MOCK DATA - not the live sensor" (mock / replay only)
constexpr int kSourceWords = 12;
}  // namespace status_id

std_msgs::msg::ColorRGBA risk_color(RiskLevel level, float alpha = 1.0f);
std_msgs::msg::ColorRGBA current_point_color();
std_msgs::msg::ColorRGBA history_point_color(float alpha);

// History appearance for a scan `age` cycles old (1 = previous scan), with `slots` = history_size.
float history_alpha(std::size_t age, std::size_t slots);
double history_point_size(const MarkerStyle &style, std::size_t age);

// 상태 글자에 함께 표시할 정보
struct StatusInfo {
  std::string connection = "UNKNOWN";  // 연결 상태 (CONNECTED 등)
  std::string scan_id;  // 스캔 번호 (모르면 빈 문자열)
};

// The "MOCK DATA / RECORDED REPLAY - not the live sensor" line (status_id::kSource); all DELETE when live.
visualization_msgs::msg::MarkerArray source_label_markers(const MarkerStyle &style,
                                                          const builtin_interfaces::msg::Time &stamp,
                                                          double lifetime_s);

// Approximate rendered width of `text` in RViz2 for a text height (Liberation Sans metrics).
double text_width_m(const std::string &text, double height_m);

// Status lines shown in RViz (also used by tests).
std::string status_risk_line(const AnalysisResult &result);
std::string status_detail_line(const AnalysisResult &result, const std::string &connection);

visualization_msgs::msg::MarkerArray build_scan_markers(const AnalysisResult &result, const ScanInput &scan,
                                                        const std::deque<HistoryScan> &history,
                                                        const MarkerStyle &style, const StatusInfo &status,
                                                        const builtin_interfaces::msg::Time &stamp);

// Published when data stops: (optionally) DELETEALL, the static guides and a gray "NO DATA" status.
visualization_msgs::msg::MarkerArray build_expired_markers(const MarkerStyle &style, const std::string &reason,
                                                           const std::string &connection,
                                                           const builtin_interfaces::msg::Time &stamp,
                                                           bool clear_first = true);

}  // namespace radar_ros2_pc
