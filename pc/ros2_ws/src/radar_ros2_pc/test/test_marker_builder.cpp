// 22 + visualization: risk colors, fading history, nearest point, expiration markers.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "radar_ros2_pc/marker_builder.hpp"

using namespace radar_ros2_pc;
using visualization_msgs::msg::Marker;

namespace {
constexpr double kDeg = M_PI / 180.0;

ScanInput scan_with_front(double t, float front) {
  ScanInput s;
  s.stamp_s = t;
  s.angle_min = -75 * kDeg;
  s.angle_increment = 15 * kDeg;
  s.ranges.assign(11, 1.8f);
  s.ranges[5] = front;
  s.ranges[0] = std::numeric_limits<float>::infinity();
  return s;
}

const Marker *find(const visualization_msgs::msg::MarkerArray &arr, const std::string &ns, int id = 0) {
  for (const auto &m : arr.markers) {
    if (m.ns == ns && m.id == id) return &m;
  }
  return nullptr;
}
}  // namespace

TEST(Markers, RiskColors) {
  auto g = risk_color(RiskLevel::kSafe);
  auto y = risk_color(RiskLevel::kWarning);
  auto r = risk_color(RiskLevel::kDanger);
  auto u = risk_color(RiskLevel::kUnknown);
  EXPECT_GT(g.g, g.r);           // green
  EXPECT_GT(y.r, 0.9f);          // yellow
  EXPECT_GT(y.g, 0.7f);
  EXPECT_GT(r.r, 0.9f);          // red
  EXPECT_LT(r.g, 0.2f);
  EXPECT_FLOAT_EQ(u.r, u.g);     // gray
  EXPECT_FLOAT_EQ(u.g, u.b);
}

TEST(Markers, ScanMarkersContent) {
  ObstacleAnalyzer a;
  ScanInput s;
  AnalysisResult res;
  for (int k = 0; k < 12; ++k) {
    s = scan_with_front(k * 1.3, 1.5f - 0.1f * k);  // ends at 0.40 m
    res = a.update(s);
  }
  MarkerStyle style;
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 100;
  auto arr = build_scan_markers(res, s, a.history(), style, {"CONNECTED", "42"}, stamp);

  for (const auto &m : arr.markers) EXPECT_EQ(m.header.frame_id, "radar_link");
  const Marker *current = find(arr, ns::kCurrent);
  ASSERT_NE(current, nullptr);
  EXPECT_EQ(current->points.size(), 10u);  // 11 slots, one invalid
  EXPECT_EQ(current->lifetime.sec, 3);     // expires in RViz if not refreshed

  // History: ages 1..9 drawn (10 cycles incl. current), older slots deleted.
  int drawn = 0;
  float prev_alpha = 2.0f;
  for (int age = 1; age < 16; ++age) {
    const Marker *h = find(arr, ns::kHistory, age);
    ASSERT_NE(h, nullptr);
    if (h->action == Marker::ADD) {
      ++drawn;
      EXPECT_LT(h->color.a, prev_alpha);  // older -> fainter
      prev_alpha = h->color.a;
    }
  }
  EXPECT_EQ(drawn, 9);

  const Marker *nearest = find(arr, ns::kNearest);
  ASSERT_NE(nearest, nullptr);
  EXPECT_EQ(nearest->action, Marker::ADD);
  EXPECT_NEAR(nearest->pose.position.y, 0.0, 1e-6);  // straight ahead
  EXPECT_GT(nearest->color.r, 0.9f);                  // 0.5 m and below -> red

  const Marker *arrow = find(arr, ns::kApproach);
  ASSERT_NE(arrow, nullptr);
  EXPECT_EQ(arrow->action, Marker::ADD);

  const Marker *text = find(arr, ns::kStatus);
  ASSERT_NE(text, nullptr);
  EXPECT_NE(text->text.find("DANGER"), std::string::npos);
  EXPECT_NE(text->text.find("APPROACHING"), std::string::npos);
  EXPECT_NE(text->text.find("scan 42"), std::string::npos);
}

TEST(Markers, NoValidSampleDeletesPointsAndNearest) {
  ObstacleAnalyzer a;
  ScanInput s = scan_with_front(0, std::numeric_limits<float>::quiet_NaN());
  s.ranges.assign(11, std::numeric_limits<float>::infinity());
  auto res = a.update(s);
  auto arr = build_scan_markers(res, s, a.history(), MarkerStyle{}, {"CONNECTED", "1"}, builtin_interfaces::msg::Time());
  EXPECT_EQ(find(arr, ns::kCurrent)->action, Marker::DELETE);
  EXPECT_EQ(find(arr, ns::kNearest)->action, Marker::DELETE);
  EXPECT_NE(find(arr, ns::kStatus)->text.find("UNKNOWN"), std::string::npos);
}

// 22. Marker expiration on data loss.
TEST(Markers, ExpiredMarkersClearEverything) {
  auto arr = build_expired_markers(MarkerStyle{}, "no /scan for 3.5 s", builtin_interfaces::msg::Time());
  ASSERT_FALSE(arr.markers.empty());
  EXPECT_EQ(arr.markers.front().action, Marker::DELETEALL);
  const Marker *text = find(arr, ns::kStatus);
  ASSERT_NE(text, nullptr);
  EXPECT_NE(text->text.find("NO DATA"), std::string::npos);
  EXPECT_FLOAT_EQ(text->color.r, text->color.g);  // gray
  for (const auto &m : arr.markers) {
    if (m.action == Marker::DELETEALL) continue;
    EXPECT_TRUE(m.ns == ns::kZones || m.ns == ns::kStatus) << m.ns;
  }
}
