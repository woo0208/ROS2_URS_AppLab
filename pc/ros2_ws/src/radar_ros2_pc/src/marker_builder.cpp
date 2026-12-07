#include "radar_ros2_pc/marker_builder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>

namespace radar_ros2_pc {
namespace {
using visualization_msgs::msg::Marker;

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kDegToRad = M_PI / 180.0;

// Layering (top-down view): guides < history < current points < nearest ring < approach arrow.
constexpr double kZGuides = -0.01;
constexpr double kZHistory = 0.01;
constexpr double kZCurrent = 0.02;
constexpr double kZNearest = 0.03;
constexpr double kZApproach = 0.04;

// 빨강·초록·파랑·투명도로 색을 만듦 (각 0~1)
std_msgs::msg::ColorRGBA rgba(float r, float g, float b, float a) {
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

const std_msgs::msg::ColorRGBA kGuideColor = rgba(0.55f, 0.60f, 0.66f, 0.45f);
const std_msgs::msg::ColorRGBA kLabelColor = rgba(0.62f, 0.66f, 0.72f, 0.70f);
const std_msgs::msg::ColorRGBA kDetailColor = rgba(0.80f, 0.82f, 0.86f, 0.95f);
const std_msgs::msg::ColorRGBA kSourceColor = rgba(1.00f, 0.70f, 0.30f, 0.95f);
const std_msgs::msg::ColorRGBA kApproachColor = rgba(0.93f, 0.45f, 0.95f, 0.95f);

geometry_msgs::msg::Point polar(double range, double angle, double z = 0.0) {
  geometry_msgs::msg::Point p;
  p.x = range * std::cos(angle);
  p.y = range * std::sin(angle);
  p.z = z;
  return p;
}

geometry_msgs::msg::Point xyz(double x, double y, double z) {
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

builtin_interfaces::msg::Duration seconds(double s) {
  builtin_interfaces::msg::Duration d;
  d.sec = static_cast<int32_t>(std::floor(s));
  d.nanosec = static_cast<uint32_t>((s - std::floor(s)) * 1e9);
  return d;
}

Marker base(const MarkerStyle &style, const builtin_interfaces::msg::Time &stamp, const char *ns, int id, int type,
            double lifetime_s) {
  Marker m;
  m.header.frame_id = style.frame_id;
  m.header.stamp = stamp;
  m.ns = ns;
  m.id = id;
  m.type = type;
  m.action = Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = m.scale.y = m.scale.z = 1.0;
  m.lifetime = seconds(lifetime_s);
  m.frame_locked = false;
  return m;
}

Marker deleted(const MarkerStyle &style, const builtin_interfaces::msg::Time &stamp, const char *ns, int id) {
  Marker m = base(style, stamp, ns, id, Marker::SPHERE, 0.0);
  m.action = Marker::DELETE;
  return m;
}

std::string fmt(const char *format, double a) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), format, a);
  return buf;
}

// Whole degrees for display; index 5 computes to -1e-8 rad, which must read "+0", not "-0".
double display_deg(double rad) {
  const double deg = std::round(rad * kRadToDeg);
  return deg == 0.0 ? 0.0 : deg;
}

// Static visual aids: thin range arcs at the risk thresholds and at the maximum range, the FOV
// edges, one short tick per measurement direction outside the max range, small range labels
// outside the FOV, and the sensor body. They never change, so they cannot leave ghosts.
void add_guides(visualization_msgs::msg::MarkerArray &out, const MarkerStyle &style,
                const builtin_interfaces::msg::Time &stamp) {
  struct Arc {
    double r;
    std_msgs::msg::ColorRGBA color;
  };
  const Arc arcs[] = {{style.danger_m, rgba(0.85f, 0.42f, 0.40f, 0.45f)},
                      {style.warning_m, rgba(0.85f, 0.75f, 0.40f, 0.40f)},
                      {style.range_max_m, kGuideColor}};
  int id = 0;
  for (const auto &arc : arcs) {
    Marker m = base(style, stamp, ns::kGuides, id++, Marker::LINE_STRIP, 0.0);
    m.scale.x = 0.006;
    m.color = arc.color;
    const int steps = 60;
    for (int i = 0; i <= steps; ++i) {
      m.points.push_back(polar(arc.r, style.fov_min_rad + (style.fov_max_rad - style.fov_min_rad) * i / steps, kZGuides));
    }
    out.markers.push_back(m);
  }

  Marker edges = base(style, stamp, ns::kGuides, id++, Marker::LINE_LIST, 0.0);
  edges.scale.x = 0.004;
  edges.color = kGuideColor;
  edges.color.a = 0.30f;
  for (double a : {style.fov_min_rad, style.fov_max_rad}) {
    edges.points.push_back(polar(0.0, a, kZGuides));
    edges.points.push_back(polar(style.range_max_m, a, kZGuides));
  }
  out.markers.push_back(edges);

  Marker ticks = base(style, stamp, ns::kGuides, id++, Marker::LINE_LIST, 0.0);
  ticks.scale.x = 0.004;
  ticks.color = kGuideColor;
  const std::size_t n = std::max<std::size_t>(style.sample_count, 2);
  for (std::size_t i = 0; i < n; ++i) {
    const double a = style.fov_min_rad + (style.fov_max_rad - style.fov_min_rad) * static_cast<double>(i) / (n - 1);
    ticks.points.push_back(polar(style.range_max_m, a, kZGuides));
    ticks.points.push_back(polar(style.range_max_m + 0.05, a, kZGuides));
  }
  out.markers.push_back(ticks);

  for (const auto &arc : arcs) {
    Marker label = base(style, stamp, ns::kGuides, id++, Marker::TEXT_VIEW_FACING, 0.0);
    label.scale.z = 0.05;
    label.color = kLabelColor;
    label.pose.position = polar(arc.r, style.fov_min_rad - 7.0 * kDegToRad, kZGuides);
    label.text = fmt("%.1fm", arc.r);  // no space: RViz2 would draw it ~0.5 m wide
    out.markers.push_back(label);
  }

  Marker sensor = base(style, stamp, ns::kGuides, id++, Marker::CUBE, 0.0);
  sensor.scale.x = 0.035;
  sensor.scale.y = 0.07;
  sensor.scale.z = 0.02;
  sensor.color = rgba(0.50f, 0.62f, 0.75f, 0.95f);
  out.markers.push_back(sensor);
}

// Liberation Sans (the RViz2 font, Arial metrics) advance widths in em.
double em_advance(char c) {
  static const double upper[26] = {0.667, 0.667, 0.722, 0.722, 0.667, 0.611, 0.778, 0.722, 0.278,
                                   0.500, 0.667, 0.556, 0.833, 0.722, 0.778, 0.667, 0.778, 0.722,
                                   0.667, 0.611, 0.722, 0.667, 0.944, 0.667, 0.667, 0.611};
  static const double lower[26] = {0.556, 0.556, 0.500, 0.556, 0.556, 0.278, 0.556, 0.556, 0.222,
                                   0.222, 0.500, 0.222, 0.833, 0.556, 0.556, 0.556, 0.556, 0.333,
                                   0.500, 0.278, 0.556, 0.500, 0.722, 0.500, 0.500, 0.500};
  if (c >= 'A' && c <= 'Z') return upper[c - 'A'];
  if (c >= 'a' && c <= 'z') return lower[c - 'a'];
  if (c >= '0' && c <= '9') return 0.556;
  switch (c) {
    case '.': case ',': case ':': case ';': case '/': case '!': case '[': case ']': case ' ': return 0.278;
    case '|': return 0.260;
    case '(': case ')': case '-': return 0.333;
    case '+': case '=': case '<': case '>': return 0.584;
    case '@': return 1.015;
    case '%': return 0.889;
    default: return 0.556;
  }
}

constexpr double kGlyphScale = 0.87;  // rendered width / (advance * scale.z), measured in RViz2 Jazzy
constexpr double kWordGap = 0.35;     // gap per space, in text heights

// One view-facing marker per word, centred on the sensor axis (y = 0), reading left to right in
// the default view (+X up => +Y is screen-left).
void add_text_line(visualization_msgs::msg::MarkerArray &out, const MarkerStyle &style,
                   const builtin_interfaces::msg::Time &stamp, int first_id, int capacity, double x, double height,
                   const std_msgs::msg::ColorRGBA &color, const std::string &text, double lifetime_s) {
  struct Word {
    std::string text;
    double gap_before;
  };
  std::vector<Word> words;
  std::string current;
  double pending_gap = 0.0;
  for (char c : text + ' ') {
    if (c != ' ') {
      current += c;
      continue;
    }
    if (!current.empty()) {
      words.push_back({current, words.empty() ? 0.0 : pending_gap});
      current.clear();
      pending_gap = 0.0;
    }
    pending_gap += kWordGap * height;  // "  " separates groups a little more than " "
  }
  if (static_cast<int>(words.size()) > capacity) words.resize(static_cast<std::size_t>(capacity));
  double total = 0.0;
  for (const auto &w : words) total += w.gap_before + text_width_m(w.text, height);
  double left = total / 2.0;
  int id = first_id;
  for (const auto &w : words) {
    left -= w.gap_before;
    const double width = text_width_m(w.text, height);
    Marker m = base(style, stamp, ns::kStatus, id++, Marker::TEXT_VIEW_FACING, lifetime_s);
    m.pose.position = xyz(x, left - width / 2.0, 0.0);
    m.scale.z = height;
    m.color = color;
    m.text = w.text;
    out.markers.push_back(m);
    left -= width;
  }
  while (id < first_id + capacity) out.markers.push_back(deleted(style, stamp, ns::kStatus, id++));
}

// Compact status block below the sensor (world coordinates, view-facing text; not a screen overlay).
void add_status(visualization_msgs::msg::MarkerArray &out, const MarkerStyle &style,
                const builtin_interfaces::msg::Time &stamp, double lifetime_s, const std::string &line0,
                const std_msgs::msg::ColorRGBA &color0, const std::string &line1) {
  add_text_line(out, style, stamp, status_id::kRisk, status_id::kRiskWords, -0.17, 0.075, color0, line0, lifetime_s);
  add_text_line(out, style, stamp, status_id::kDetail, status_id::kDetailWords, -0.29, 0.05, kDetailColor, line1,
                lifetime_s);
  for (auto &m : source_label_markers(style, stamp, lifetime_s).markers) out.markers.push_back(std::move(m));
}

}  // namespace

double text_width_m(const std::string &text, double height_m) {
  double em = 0.0;
  for (char c : text) em += em_advance(c);
  return em * kGlyphScale * height_m;
}

visualization_msgs::msg::MarkerArray source_label_markers(const MarkerStyle &style,
                                                          const builtin_interfaces::msg::Time &stamp,
                                                          double lifetime_s) {
  visualization_msgs::msg::MarkerArray out;
  const std::string text = style.source_label.empty() ? "" : style.source_label + " (not the live sensor)";
  add_text_line(out, style, stamp, status_id::kSource, status_id::kSourceWords, -0.39, 0.045, kSourceColor, text,
                lifetime_s);
  return out;
}

std_msgs::msg::ColorRGBA risk_color(RiskLevel level, float alpha) {
  switch (level) {
    case RiskLevel::kSafe: return rgba(0.20f, 0.85f, 0.35f, alpha);
    case RiskLevel::kWarning: return rgba(1.0f, 0.85f, 0.10f, alpha);
    case RiskLevel::kDanger: return rgba(1.0f, 0.18f, 0.15f, alpha);
    default: return rgba(0.60f, 0.60f, 0.60f, alpha);
  }
}

std_msgs::msg::ColorRGBA current_point_color() { return rgba(0.40f, 0.92f, 1.0f, 1.0f); }

std_msgs::msg::ColorRGBA history_point_color(float alpha) { return rgba(0.45f, 0.62f, 0.75f, alpha); }

float history_alpha(std::size_t age, std::size_t slots) {
  if (slots <= 2) return 0.5f;
  const double t = std::clamp(static_cast<double>(age - 1) / static_cast<double>(slots - 2), 0.0, 1.0);
  return static_cast<float>(0.50 - 0.42 * t);  // previous scan 0.50 ... oldest 0.08
}

double history_point_size(const MarkerStyle &style, std::size_t age) {
  const std::size_t slots = std::max<std::size_t>(style.history_size, 1);
  const double t = slots <= 2 ? 0.0
                              : std::clamp(static_cast<double>(age - 1) / static_cast<double>(slots - 2), 0.0, 1.0);
  return style.history_point_size_m * (1.0 - 0.3 * t);
}

std::string status_risk_line(const AnalysisResult &result) {
  char buf[96];
  if (result.min_distance_m && result.min_angle_rad) {
    std::snprintf(buf, sizeof(buf), "%s  %.2f m @ %+.0f deg", to_string(result.risk), *result.min_distance_m,
                  display_deg(*result.min_angle_rad));
  } else {
    std::snprintf(buf, sizeof(buf), "%s  no valid echo", to_string(result.risk));
  }
  return buf;
}

std::string status_detail_line(const AnalysisResult &result, const std::string &connection) {
  char buf[160];
  std::string approach;
  if (result.approach == ApproachStatus::kApproaching && result.approach_evidence) {
    std::snprintf(buf, sizeof(buf), "APPROACHING %+.0f deg (%+.2f m / %d scans)",
                  display_deg(result.approach_evidence->angle_rad), result.approach_evidence->change_m,
                  result.approach_evidence->consecutive);
    approach = buf;
  } else {
    approach = std::string("approach ") + to_string(result.approach);
  }
  std::snprintf(buf, sizeof(buf), "  |  valid %d/%d  |  link %s", result.valid_count, result.sample_count,
                connection.c_str());
  return approach + buf;
}

visualization_msgs::msg::MarkerArray build_scan_markers(const AnalysisResult &result, const ScanInput &scan,
                                                        const std::deque<HistoryScan> &history,
                                                        const MarkerStyle &style, const StatusInfo &status,
                                                        const builtin_interfaces::msg::Time &stamp) {
  visualization_msgs::msg::MarkerArray out;
  add_guides(out, style, stamp);
  const double life = style.lifetime_s;

  // Current scan: one small point per valid sample, exactly at its measured range and angle.
  Marker current = base(style, stamp, ns::kCurrent, 0, Marker::SPHERE_LIST, life);
  current.scale.x = current.scale.y = current.scale.z = style.point_size_m;
  current.color = current_point_color();
  Marker rays = base(style, stamp, ns::kRays, 0, Marker::LINE_LIST, life);
  rays.scale.x = 0.003;
  rays.color = rgba(0.55f, 0.70f, 0.80f, 0.22f);
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const float r = scan.ranges[i];
    if (!is_valid_range(r, scan.range_min, scan.range_max)) continue;  // invalid: no point, no ray
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    current.points.push_back(polar(r, angle, kZCurrent));
    rays.points.push_back(polar(0.0, angle, kZCurrent));
    rays.points.push_back(polar(r, angle, kZCurrent));
  }
  if (current.points.empty()) current.action = Marker::DELETE;
  out.markers.push_back(current);
  if (style.show_rays) {
    if (rays.points.empty()) rays.action = Marker::DELETE;
    out.markers.push_back(rays);
  }

  // History: history.back() is the current scan (drawn above); ages 1..slots-1 are drawn smaller,
  // fainter and in a neutral color. Unused ids are DELETEd so the 11th scan really drops the oldest.
  const std::size_t slots = std::max<std::size_t>(style.history_size, 1);
  const std::size_t n = history.size();
  for (std::size_t age = 1; age < slots; ++age) {
    Marker h = base(style, stamp, ns::kHistory, static_cast<int>(age), Marker::SPHERE_LIST, life);
    if (age < n) {
      const auto &past = history[n - 1 - age];
      h.scale.x = h.scale.y = h.scale.z = history_point_size(style, age);
      h.color = history_point_color(history_alpha(age, slots));
      const double z = kZHistory - 0.0005 * static_cast<double>(age);  // newer on top
      for (const auto &p : past.points) h.points.push_back(polar(p.range_m, p.angle_rad, z));
    }
    if (h.points.empty()) h.action = Marker::DELETE;
    out.markers.push_back(h);
  }

  // Nearest valid sample: a thin ring in the current risk color around (not over) the point.
  Marker nearest = base(style, stamp, ns::kNearest, 0, Marker::LINE_STRIP, life);
  if (result.min_distance_m && result.min_angle_rad) {
    nearest.pose.position = polar(*result.min_distance_m, *result.min_angle_rad, kZNearest);
    nearest.scale.x = 0.007;
    nearest.color = risk_color(result.risk, 0.95f);
    const double radius = style.nearest_ring_diameter_m / 2.0;
    const int steps = 32;
    for (int i = 0; i <= steps; ++i) {
      const double a = 2.0 * M_PI * i / steps;
      nearest.points.push_back(xyz(radius * std::cos(a), radius * std::sin(a), 0.0));
    }
  } else {
    nearest.action = Marker::DELETE;
  }
  out.markers.push_back(nearest);

  // Approach: one short arrow just outside the maximum range, pointing in along the direction
  // that is approaching. It marks a direction only; no object track is inferred.
  Marker arrow = base(style, stamp, ns::kApproach, 0, Marker::ARROW, life);
  if (result.approach == ApproachStatus::kApproaching && result.approach_evidence) {
    const double rim = style.range_max_m + 0.08;
    arrow.points.push_back(polar(rim + 0.20, result.approach_evidence->angle_rad, kZApproach));
    arrow.points.push_back(polar(rim, result.approach_evidence->angle_rad, kZApproach));
    arrow.scale.x = 0.018;  // shaft diameter
    arrow.scale.y = 0.05;   // head diameter
    arrow.scale.z = 0.05;   // head length
    arrow.color = kApproachColor;
  } else {
    arrow.action = Marker::DELETE;
  }
  out.markers.push_back(arrow);

  add_status(out, style, stamp, life, status_risk_line(result), risk_color(result.risk, 1.0f),
             status_detail_line(result, status.connection));
  return out;
}

// 데이터가 끊겼을 때의 화면: (clear_first면 먼저 모두 지우고) 부채꼴 안내선과 회색 "UNKNOWN NO DATA" 글자,
// 그 아래 이유와 연결 상태만 그림
visualization_msgs::msg::MarkerArray build_expired_markers(const MarkerStyle &style, const std::string &reason,
                                                           const std::string &connection,
                                                           const builtin_interfaces::msg::Time &stamp,
                                                           bool clear_first) {
  visualization_msgs::msg::MarkerArray out;
  if (clear_first) {
    Marker clear;
    clear.header.frame_id = style.frame_id;
    clear.header.stamp = stamp;
    clear.action = Marker::DELETEALL;
    out.markers.push_back(clear);
  }
  add_guides(out, style, stamp);
  add_status(out, style, stamp, 0.0, "UNKNOWN  NO DATA", risk_color(RiskLevel::kUnknown, 1.0f),
             reason + "  |  link " + connection);
  return out;
}

}  // namespace radar_ros2_pc
