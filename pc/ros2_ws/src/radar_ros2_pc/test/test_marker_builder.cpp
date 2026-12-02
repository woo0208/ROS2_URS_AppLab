// RViz2 marker design: data markers only at measured positions, invalid samples excluded, exactly
// 10 scan cycles with fading neutral history and proper deletion, nearest ring, approach arrow
// lifecycle, status lines, source label, diagnostic rays off by default, expiry.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "radar_ros2_pc/marker_builder.hpp"

using namespace radar_ros2_pc;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace {
constexpr double kDeg = M_PI / 180.0;
constexpr float kInf = std::numeric_limits<float>::infinity();

ScanInput scan_with_front(double t, float front) {
  ScanInput s;
  s.stamp_s = t;
  s.angle_min = -75 * kDeg;
  s.angle_increment = 15 * kDeg;
  s.ranges.assign(11, 1.8f);
  s.ranges[5] = front;
  s.ranges[0] = kInf;  // echo_timeout
  return s;
}

const Marker *find(const MarkerArray &arr, const std::string &ns, int id = 0) {
  for (const auto &m : arr.markers) {
    if (m.ns == ns && m.id == id) return &m;
  }
  return nullptr;
}

std::size_t count_ns(const MarkerArray &arr, const std::string &ns) {
  std::size_t n = 0;
  for (const auto &m : arr.markers) n += m.ns == ns;
  return n;
}

MarkerArray build(ObstacleAnalyzer &a, const ScanInput &s, const AnalysisResult &r, MarkerStyle style = {},
                  const std::string &conn = "CONNECTED") {
  return build_scan_markers(r, s, a.history(), style, {conn, "42"}, builtin_interfaces::msg::Time());
}

bool same_point(const geometry_msgs::msg::Point &p, double range, double angle) {
  return std::fabs(p.x - range * std::cos(angle)) < 1e-9 && std::fabs(p.y - range * std::sin(angle)) < 1e-9;
}

// Status words of one line (ids [first, first + capacity)), joined with single spaces.
std::vector<const Marker *> words(const MarkerArray &arr, int first, int capacity) {
  std::vector<const Marker *> out;
  for (int id = first; id < first + capacity; ++id) {
    const Marker *m = find(arr, ns::kStatus, id);
    if (m && m->action == Marker::ADD) out.push_back(m);
  }
  return out;
}

std::string line(const MarkerArray &arr, int first, int capacity) {
  std::string s;
  for (const Marker *m : words(arr, first, capacity)) s += (s.empty() ? "" : " ") + m->text;
  return s;
}

std::string squeeze(const std::string &text) {  // collapse runs of spaces
  std::string out;
  for (char c : text) {
    if (c == ' ' && (out.empty() || out.back() == ' ')) continue;
    out += c;
  }
  if (!out.empty() && out.back() == ' ') out.pop_back();
  return out;
}

std::string risk_line(const MarkerArray &a) { return line(a, status_id::kRisk, status_id::kRiskWords); }
std::string detail_line(const MarkerArray &a) { return line(a, status_id::kDetail, status_id::kDetailWords); }
std::string source_line(const MarkerArray &a) { return line(a, status_id::kSource, status_id::kSourceWords); }
}  // namespace

TEST(Markers, RiskColors) {
  auto g = risk_color(RiskLevel::kSafe);
  auto y = risk_color(RiskLevel::kWarning);
  auto r = risk_color(RiskLevel::kDanger);
  auto u = risk_color(RiskLevel::kUnknown);
  EXPECT_GT(g.g, g.r);  // green
  EXPECT_GT(g.g, g.b);
  EXPECT_GT(y.r, 0.9f);  // yellow
  EXPECT_GT(y.g, 0.7f);
  EXPECT_LT(y.b, 0.3f);
  EXPECT_GT(r.r, 0.9f);  // red
  EXPECT_LT(r.g, 0.3f);
  EXPECT_FLOAT_EQ(u.r, u.g);  // gray
  EXPECT_FLOAT_EQ(u.g, u.b);
}

// Current points: one per valid sample, exactly at (range, angle); invalid samples never drawn.
TEST(Markers, CurrentPointsAreExactlyTheValidMeasurements) {
  ScanInput s = scan_with_front(0, 0.73f);
  s.ranges[1] = -kInf;                                    // too_near
  s.ranges[2] = std::numeric_limits<float>::quiet_NaN();  // no_echo
  s.ranges[3] = 2.5f;                                     // beyond range_max
  s.ranges[4] = 0.01f;                                    // below range_min
  ObstacleAnalyzer a;
  const auto r = a.update(s);
  const auto arr = build(a, s, r);
  const Marker *cur = find(arr, ns::kCurrent);
  ASSERT_NE(cur, nullptr);
  EXPECT_EQ(cur->type, Marker::SPHERE_LIST);
  EXPECT_EQ(cur->action, Marker::ADD);
  ASSERT_EQ(cur->points.size(), 6u);  // slots 5..10
  for (std::size_t k = 0; k < 6; ++k) {
    const std::size_t i = 5 + k;
    EXPECT_TRUE(same_point(cur->points[k], s.ranges[i], s.angle_min + i * s.angle_increment)) << i;
  }
  EXPECT_GE(cur->scale.x, 0.04);  // small, clear points (0.04-0.06 m)
  EXPECT_LE(cur->scale.x, 0.06);
  EXPECT_EQ(cur->lifetime.sec, 3);
}

// No artificial measurements: data-bearing markers contain only input samples.
TEST(Markers, NoArtificialMeasurements) {
  ObstacleAnalyzer a;
  std::vector<ScanInput> inputs;
  AnalysisResult r;
  for (int k = 0; k < 12; ++k) {
    inputs.push_back(scan_with_front(k * 1.3, 1.6f - 0.1f * k));
    inputs.back().ranges[3 + (k % 2)] = std::numeric_limits<float>::quiet_NaN();
    r = a.update(inputs.back());
  }
  const auto arr = build(a, inputs.back(), r);
  std::size_t data_points = 0;
  for (const auto &m : arr.markers) {
    if (m.type != Marker::SPHERE_LIST && m.type != Marker::POINTS && m.type != Marker::CUBE_LIST) continue;
    EXPECT_TRUE(m.ns == ns::kCurrent || m.ns == ns::kHistory) << "unexpected point marker " << m.ns;
    if (m.action != Marker::ADD) continue;
    const ScanInput &src = inputs[inputs.size() - 1 - (m.ns == ns::kCurrent ? 0 : static_cast<std::size_t>(m.id))];
    for (const auto &p : m.points) {
      bool matched = false;
      for (std::size_t i = 0; i < src.ranges.size(); ++i) {
        if (is_valid_range(src.ranges[i], src.range_min, src.range_max) &&
            same_point(p, src.ranges[i], src.angle_min + i * src.angle_increment)) {
          matched = true;
        }
      }
      EXPECT_TRUE(matched) << m.ns << "/" << m.id << " point (" << p.x << ", " << p.y << ")";
      ++data_points;
    }
  }
  EXPECT_EQ(data_points, 10u * 9u);  // 10 cycles x 9 valid samples, nothing added
}

// Exactly 10 cycles: current + 9 fading, smaller, neutral history markers; nothing beyond.
TEST(Markers, HistoryKeepsTenCyclesAndFades) {
  ObstacleAnalyzer a;
  ScanInput s;
  AnalysisResult r;
  for (int k = 0; k < 12; ++k) {
    s = scan_with_front(k * 1.3, 1.5f - 0.1f * k);
    r = a.update(s);
  }
  const auto arr = build(a, s, r);
  EXPECT_EQ(count_ns(arr, ns::kHistory), 9u);  // ids 1..9
  float prev_alpha = 2.0f;
  double prev_size = 1.0;
  for (int age = 1; age <= 9; ++age) {
    const Marker *h = find(arr, ns::kHistory, age);
    ASSERT_NE(h, nullptr) << age;
    EXPECT_EQ(h->action, Marker::ADD);
    EXPECT_LT(h->color.a, prev_alpha);  // older -> fainter
    EXPECT_LE(h->scale.x, prev_size);   // older -> not larger
    EXPECT_LT(h->scale.x, find(arr, ns::kCurrent)->scale.x);
    prev_alpha = h->color.a;
    prev_size = h->scale.x;
    const float front = 1.5f - 0.1f * (11 - age);  // the front sample of the scan `age` cycles ago
    bool has_front = false;
    for (const auto &p : h->points) has_front = has_front || same_point(p, front, 0.0);
    EXPECT_TRUE(has_front) << "age " << age;
  }
  EXPECT_LE(find(arr, ns::kHistory, 9)->color.a, 0.1f);
  EXPECT_EQ(find(arr, ns::kHistory, 10), nullptr);
}

TEST(Markers, HistoryIsNeutralNotRiskColored) {
  ObstacleAnalyzer danger_a, safe_a;
  AnalysisResult rd, rs;
  ScanInput sd, ss;
  for (int k = 0; k < 3; ++k) {
    sd = scan_with_front(k, 0.3f);
    rd = danger_a.update(sd);
    ss = scan_with_front(k, 1.9f);
    rs = safe_a.update(ss);
  }
  ASSERT_EQ(rd.risk, RiskLevel::kDanger);
  ASSERT_EQ(rs.risk, RiskLevel::kSafe);
  const auto hd = *find(build(danger_a, sd, rd), ns::kHistory, 1);
  const auto hs = *find(build(safe_a, ss, rs), ns::kHistory, 1);
  EXPECT_FLOAT_EQ(hd.color.r, hs.color.r);
  EXPECT_FLOAT_EQ(hd.color.g, hs.color.g);
  EXPECT_FLOAT_EQ(hd.color.b, hs.color.b);
  const auto cd = *find(build(danger_a, sd, rd), ns::kCurrent);
  EXPECT_FLOAT_EQ(cd.color.r, current_point_color().r);  // current points: one consistent color
  EXPECT_FLOAT_EQ(cd.color.g, current_point_color().g);
}

TEST(Markers, UnusedAndResetHistorySlotsAreDeleted) {
  ObstacleAnalyzer a;
  ScanInput s = scan_with_front(0, 1.0f);
  auto r = a.update(s);
  r = a.update(scan_with_front(1.3, 1.0f));
  const auto arr = build(a, s, r);
  EXPECT_EQ(find(arr, ns::kHistory, 1)->action, Marker::ADD);
  for (int age = 2; age <= 9; ++age) EXPECT_EQ(find(arr, ns::kHistory, age)->action, Marker::DELETE) << age;
  a.reset("link lost");
  r = a.update(scan_with_front(10, 1.0f));
  const auto after = build(a, s, r);
  for (int age = 1; age <= 9; ++age) EXPECT_EQ(find(after, ns::kHistory, age)->action, Marker::DELETE) << age;
}

TEST(Markers, NearestIsASmallRiskColoredRing) {
  ObstacleAnalyzer a;
  ScanInput s = scan_with_front(0, 0.42f);
  s.ranges[8] = 0.9f;
  const auto r = a.update(s);
  const auto arr = build(a, s, r);
  const Marker *n = find(arr, ns::kNearest);
  ASSERT_NE(n, nullptr);
  EXPECT_EQ(n->action, Marker::ADD);
  EXPECT_EQ(n->type, Marker::LINE_STRIP);
  EXPECT_TRUE(same_point(n->pose.position, 0.42f, 0.0));  // centered on the 0.42 m sample
  double max_r = 0.0;
  for (const auto &p : n->points) max_r = std::max(max_r, std::hypot(p.x, p.y));
  EXPECT_GE(2 * max_r, 0.06);
  EXPECT_LE(2 * max_r, 0.08 + 1e-9);
  EXPECT_GT(2 * max_r, find(arr, ns::kCurrent)->scale.x) << "the ring surrounds, not covers, the point";
  EXPECT_GT(n->color.r, 0.9f);  // DANGER red
  EXPECT_LT(n->color.g, 0.3f);
}

TEST(Markers, ApproachArrowLifecycle) {
  ObstacleAnalyzer a;
  ScanInput s;
  AnalysisResult r;
  for (int k = 0; k < 4; ++k) {
    s = scan_with_front(k * 1.3, 1.6f - 0.12f * k);
    r = a.update(s);
  }
  ASSERT_EQ(r.approach, ApproachStatus::kApproaching);
  const auto arr = build(a, s, r);
  const Marker *arrow = find(arr, ns::kApproach);
  ASSERT_NE(arrow, nullptr);
  EXPECT_EQ(arrow->action, Marker::ADD);
  ASSERT_EQ(arrow->points.size(), 2u);
  EXPECT_NEAR(std::atan2(arrow->points[0].y, arrow->points[0].x), 0.0, 1e-9);  // the approaching direction
  const double tail = std::hypot(arrow->points[0].x, arrow->points[0].y);
  const double tip = std::hypot(arrow->points[1].x, arrow->points[1].y);
  EXPECT_GT(tip, 2.0) << "outside the data area: never covers a measurement";
  EXPECT_GT(tail, tip) << "points towards the sensor";
  for (int k = 4; k < 8; ++k) {  // the target stops
    s = scan_with_front(k * 1.3, 1.6f - 0.12f * 3);
    r = a.update(s);
  }
  ASSERT_EQ(r.approach, ApproachStatus::kNotApproaching);
  EXPECT_EQ(find(build(a, s, r), ns::kApproach)->action, Marker::DELETE);
}

TEST(Markers, StatusLines) {
  ObstacleAnalyzer a;
  ScanInput s;
  AnalysisResult r;
  for (int k = 0; k < 12; ++k) {
    s = scan_with_front(k * 1.3, 1.5f - 0.1f * k);  // ends at 0.40 m, approaching
    r = a.update(s);
  }
  const auto arr = build(a, s, r);
  EXPECT_EQ(status_risk_line(r), "DANGER  0.40 m @ +0 deg");
  EXPECT_EQ(risk_line(arr), squeeze(status_risk_line(r)));
  EXPECT_EQ(detail_line(arr), squeeze(status_detail_line(r, "CONNECTED")));
  const std::string detail = detail_line(arr);
  EXPECT_NE(detail.find("APPROACHING +0 deg"), std::string::npos) << detail;
  EXPECT_NE(detail.find("valid 10/11"), std::string::npos);
  EXPECT_NE(detail.find("link CONNECTED"), std::string::npos);
  EXPECT_TRUE(source_line(arr).empty()) << "no source label for live data";
  const Marker *risk = words(arr, status_id::kRisk, status_id::kRiskWords).front();
  EXPECT_GT(risk->color.r, 0.9f);
  EXPECT_LT(risk->scale.z, 0.1);  // compact text
  EXPECT_LT(risk->pose.position.x, 0.0) << "status sits below the sensor, outside the data fan";
  for (const auto &m : arr.markers) {
    if (m.ns == ns::kStatus && m.action == Marker::ADD) {
      EXPECT_EQ(m.text.find(' '), std::string::npos) << "RViz2 renders spaces ~0.5 m wide: '" << m.text << "'";
    }
  }

  ObstacleAnalyzer b;
  ScanInput none = scan_with_front(0, kInf);
  none.ranges.assign(11, kInf);
  const auto rn = b.update(none);
  const auto arr2 = build(b, none, rn);
  EXPECT_EQ(risk_line(arr2), "UNKNOWN no valid echo");
  EXPECT_EQ(find(arr2, ns::kCurrent)->action, Marker::DELETE);
  EXPECT_EQ(find(arr2, ns::kNearest)->action, Marker::DELETE);
}

// Words of a line are laid out side by side without overlap, centred on the sensor axis, and every
// id of the line's capacity is sent (ADD or DELETE), so a shorter line never leaves stale words.
TEST(Markers, StatusTextLayout) {
  ObstacleAnalyzer a;
  const ScanInput s = scan_with_front(0, 0.8f);
  const auto r = a.update(s);
  const auto arr = build(a, s, r);
  for (const auto &[first, capacity] : {std::pair<int, int>{status_id::kRisk, status_id::kRiskWords},
                                        {status_id::kDetail, status_id::kDetailWords},
                                        {status_id::kSource, status_id::kSourceWords}}) {
    for (int id = first; id < first + capacity; ++id) ASSERT_NE(find(arr, ns::kStatus, id), nullptr) << id;
    const auto w = words(arr, first, capacity);
    for (std::size_t i = 1; i < w.size(); ++i) {
      const double h = w[i]->scale.z;
      const double right_of_prev = w[i - 1]->pose.position.y - text_width_m(w[i - 1]->text, h) / 2.0;
      const double left_of_this = w[i]->pose.position.y + text_width_m(w[i]->text, h) / 2.0;
      EXPECT_GT(right_of_prev, left_of_this) << "'" << w[i - 1]->text << "' / '" << w[i]->text << "'";
      EXPECT_LT(right_of_prev - left_of_this, 0.8 * h) << "gap stays a normal word gap";
      EXPECT_DOUBLE_EQ(w[i]->pose.position.x, w[0]->pose.position.x);
    }
    if (!w.empty()) {
      const double h = w[0]->scale.z;
      const double left = w.front()->pose.position.y + text_width_m(w.front()->text, h) / 2.0;
      const double right = w.back()->pose.position.y - text_width_m(w.back()->text, h) / 2.0;
      EXPECT_NEAR(left + right, 0.0, 1e-9) << "centred";
      EXPECT_LT(left - right, 3.6) << "fits the 4 m wide view";
    }
  }
}

TEST(Markers, SourceLabelForMockAndReplay) {
  ObstacleAnalyzer a;
  const ScanInput s = scan_with_front(0, 1.0f);
  const auto r = a.update(s);
  MarkerStyle style;
  style.source_label = "RECORDED REPLAY";
  const auto arr = build(a, s, r, style);
  EXPECT_EQ(source_line(arr), "RECORDED REPLAY (not the live sensor)");
  const auto update = source_label_markers(style, builtin_interfaces::msg::Time(), 3.0);
  EXPECT_EQ(source_line(update), "RECORDED REPLAY (not the live sensor)");
  for (const auto &m : update.markers) EXPECT_EQ(m.ns, ns::kStatus);
  EXPECT_EQ(update.markers.size(), static_cast<std::size_t>(status_id::kSourceWords));
}

TEST(Markers, DiagnosticRaysOffByDefaultAndFaintWhenEnabled) {
  ObstacleAnalyzer a;
  const ScanInput s = scan_with_front(0, 0.8f);
  const auto r = a.update(s);
  EXPECT_EQ(count_ns(build(a, s, r), ns::kRays), 0u);
  MarkerStyle style;
  style.show_rays = true;
  const auto arr = build(a, s, r, style);
  const Marker *rays = find(arr, ns::kRays);
  ASSERT_NE(rays, nullptr);
  EXPECT_LE(rays->scale.x, 0.005);
  EXPECT_LE(rays->color.a, 0.3f);
  ASSERT_EQ(rays->points.size(), 2u * 10u);  // valid samples only (slot 0 is +inf)
  for (std::size_t k = 1; k < rays->points.size(); k += 2) {
    EXPECT_LE(std::hypot(rays->points[k].x, rays->points[k].y), 1.8 + 1e-6) << "ends at the measurement";
  }
}

TEST(Markers, GuidesAreStaticAndSubtle) {
  ObstacleAnalyzer a;
  const ScanInput s = scan_with_front(0, 1.0f);
  const auto r = a.update(s);
  const auto arr = build(a, s, r);
  std::size_t guides = 0;
  for (const auto &m : arr.markers) {
    EXPECT_EQ(m.header.frame_id, "radar_link");
    if (m.ns != ns::kGuides) continue;
    ++guides;
    EXPECT_EQ(m.lifetime.sec, 0);
    EXPECT_EQ(m.lifetime.nanosec, 0u);
    if (m.type == Marker::LINE_STRIP || m.type == Marker::LINE_LIST) {
      EXPECT_LE(m.scale.x, 0.01);
      EXPECT_LE(m.color.a, 0.5f);
    }
  }
  EXPECT_EQ(guides, 9u);  // 3 arcs, FOV edges, direction ticks, 3 labels, sensor
}

// Marker expiration on data loss.
TEST(Markers, ExpiredMarkersClearEverything) {
  auto arr = build_expired_markers(MarkerStyle{}, "no /scan for 3.5 s", "CONNECTED", builtin_interfaces::msg::Time());
  ASSERT_FALSE(arr.markers.empty());
  EXPECT_EQ(arr.markers.front().action, Marker::DELETEALL);
  EXPECT_EQ(risk_line(arr), "UNKNOWN NO DATA");
  const Marker *text = find(arr, ns::kStatus, status_id::kRisk);
  ASSERT_NE(text, nullptr);
  EXPECT_FLOAT_EQ(text->color.r, text->color.g);  // gray
  EXPECT_NE(detail_line(arr).find("link CONNECTED"), std::string::npos);
  for (const auto &m : arr.markers) {
    if (m.action == Marker::DELETEALL) continue;
    EXPECT_TRUE(m.ns == ns::kGuides || m.ns == ns::kStatus) << m.ns;
  }
  auto refresh = build_expired_markers(MarkerStyle{}, "x", "DISCONNECTED", builtin_interfaces::msg::Time(), false);
  for (const auto &m : refresh.markers) EXPECT_NE(m.action, Marker::DELETEALL);
}
