// Unit tests for the ROS-independent analysis core. Test numbers refer to the required
// mock test list in docs/TEST_REPORT.md.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "radar_ros2_pc/obstacle_analysis.hpp"

using namespace radar_ros2_pc;

namespace {
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr double kDeg = M_PI / 180.0;

ScanInput make_scan(double t, std::vector<float> ranges) {
  ScanInput s;
  s.stamp_s = t;
  s.angle_min = -75 * kDeg;
  s.angle_increment = 15 * kDeg;
  s.range_min = 0.02;
  s.range_max = 2.0;
  s.ranges = std::move(ranges);
  return s;
}

std::vector<float> flat(float r) { return std::vector<float>(11, r); }

std::vector<float> with_front(float base, float front) {
  auto v = flat(base);
  v[5] = front;
  return v;
}
}  // namespace

// 1/2. Normal scan, all measurements valid.
TEST(Analysis, AllValidNormalScan) {
  ObstacleAnalyzer a;
  auto r = a.update(make_scan(0, {1.7f, 1.45f, 1.2f, 1.1f, 0.95f, 0.82f, 0.9f, 1.3f, 1.6f, 1.8f, 1.9f}));
  EXPECT_EQ(r.sample_count, 11);
  EXPECT_EQ(r.valid_count, 11);
  ASSERT_TRUE(r.min_distance_m);
  EXPECT_NEAR(*r.min_distance_m, 0.82, 1e-6);
  EXPECT_EQ(r.min_index, 5);
  EXPECT_NEAR(*r.min_angle_rad, 0.0, 1e-9);
  EXPECT_EQ(r.risk, RiskLevel::kWarning);
}

// 3. Some invalid: they are skipped, never treated as 0 m.
TEST(Analysis, SomeInvalidIgnored) {
  ObstacleAnalyzer a;
  auto v = flat(1.5f);
  v[0] = kInf;
  v[3] = kNaN;
  v[9] = -kInf;
  v[10] = 0.0f;  // below range_min: invalid
  auto r = a.update(make_scan(0, v));
  EXPECT_EQ(r.valid_count, 7);
  ASSERT_TRUE(r.min_distance_m);
  EXPECT_NEAR(*r.min_distance_m, 1.5, 1e-6);
  EXPECT_EQ(r.risk, RiskLevel::kSafe);
}

// 4/12. All invalid -> UNKNOWN, no minimum distance.
TEST(Analysis, AllInvalidUnknown) {
  ObstacleAnalyzer a;
  auto r = a.update(make_scan(0, flat(kInf)));
  EXPECT_EQ(r.valid_count, 0);
  EXPECT_FALSE(r.min_distance_m.has_value());
  EXPECT_EQ(r.risk, RiskLevel::kUnknown);
  EXPECT_EQ(r.approach, ApproachStatus::kUnknown);
  // A previously DANGER state also becomes UNKNOWN when nothing valid is seen.
  a.update(make_scan(1, with_front(1.8f, 0.3f)));
  EXPECT_EQ(a.update(make_scan(2, flat(kNaN))).risk, RiskLevel::kUnknown);
}

// 9/10/11. Thresholds (inclusive boundaries).
TEST(Analysis, Thresholds) {
  EXPECT_EQ(classify_distance(1.5, 0.5, 1.0), RiskLevel::kSafe);
  EXPECT_EQ(classify_distance(1.0001, 0.5, 1.0), RiskLevel::kSafe);
  EXPECT_EQ(classify_distance(1.0, 0.5, 1.0), RiskLevel::kWarning);
  EXPECT_EQ(classify_distance(0.8, 0.5, 1.0), RiskLevel::kWarning);
  EXPECT_EQ(classify_distance(0.5, 0.5, 1.0), RiskLevel::kDanger);
  EXPECT_EQ(classify_distance(0.1, 0.5, 1.0), RiskLevel::kDanger);
  ObstacleAnalyzer a;
  EXPECT_EQ(a.update(make_scan(0, with_front(1.8f, 1.5f))).risk, RiskLevel::kSafe);
  ObstacleAnalyzer b;
  EXPECT_EQ(b.update(make_scan(0, with_front(1.8f, 0.8f))).risk, RiskLevel::kWarning);
  ObstacleAnalyzer c;
  EXPECT_EQ(c.update(make_scan(0, with_front(1.8f, 0.35f))).risk, RiskLevel::kDanger);
}

// 13. Hysteresis: escalation is immediate, de-escalation needs +0.05 m clearance.
TEST(Analysis, Hysteresis) {
  ObstacleAnalyzer a;
  double t = 0;
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.60f))).risk, RiskLevel::kWarning);
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.48f))).risk, RiskLevel::kDanger);
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.52f))).risk, RiskLevel::kDanger);  // raw WARNING
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.545f))).risk, RiskLevel::kDanger);  // inside clearance
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.56f))).risk, RiskLevel::kWarning);
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 1.02f))).risk, RiskLevel::kWarning);  // raw SAFE
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 1.06f))).risk, RiskLevel::kSafe);
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.99f))).risk, RiskLevel::kWarning);
  // Big jump from DANGER straight to far away.
  a.update(make_scan(t++, with_front(1.8f, 0.30f)));
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 1.50f))).risk, RiskLevel::kSafe);
}

// 14. Approaching: two consecutive qualifying decreases in the same direction.
TEST(Analysis, Approaching) {
  ObstacleAnalyzer a;
  auto r1 = a.update(make_scan(0.0, with_front(1.8f, 1.60f)));
  EXPECT_EQ(r1.approach, ApproachStatus::kUnknown);  // no history
  auto r2 = a.update(make_scan(1.3, with_front(1.8f, 1.48f)));
  EXPECT_EQ(r2.approach, ApproachStatus::kUnknown);  // one decrease, still insufficient history
  auto r3 = a.update(make_scan(2.6, with_front(1.8f, 1.36f)));
  ASSERT_EQ(r3.approach, ApproachStatus::kApproaching);
  ASSERT_TRUE(r3.approach_evidence);
  EXPECT_EQ(r3.approach_evidence->sample_index, 5);
  EXPECT_NEAR(r3.approach_evidence->angle_rad, 0.0, 1e-9);
  EXPECT_NEAR(r3.approach_evidence->start_m, 1.60, 1e-6);
  EXPECT_NEAR(r3.approach_evidence->latest_m, 1.36, 1e-6);
  EXPECT_NEAR(r3.approach_evidence->change_m, -0.24, 1e-6);
  EXPECT_EQ(r3.approach_evidence->consecutive, 2);
  EXPECT_EQ(a.update(make_scan(3.9, with_front(1.8f, 1.24f))).approach, ApproachStatus::kApproaching);
  // Target stops -> no longer approaching.
  EXPECT_EQ(a.update(make_scan(5.2, with_front(1.8f, 1.24f))).approach, ApproachStatus::kNotApproaching);
}

// 15. Stationary obstacle -> NOT_APPROACHING once history is sufficient.
TEST(Analysis, Stationary) {
  ObstacleAnalyzer a;
  AnalysisResult r;
  for (int k = 0; k < 6; ++k) r = a.update(make_scan(k * 1.3, with_front(1.8f, 0.90f)));
  EXPECT_EQ(r.approach, ApproachStatus::kNotApproaching);
  EXPECT_EQ(r.risk, RiskLevel::kWarning);
}

// 16. Measurement noise: +-2 cm jitter and an isolated one-scan spike are not an approach.
TEST(Analysis, NoiseAndIsolatedSpikeRejected) {
  ObstacleAnalyzer a;
  const float seq[] = {1.20f, 1.18f, 1.21f, 1.19f, 0.80f, 1.20f, 1.22f, 1.18f, 1.20f};
  for (int k = 0; k < 9; ++k) {
    auto r = a.update(make_scan(k * 1.3, with_front(1.8f, seq[k])));
    EXPECT_NE(r.approach, ApproachStatus::kApproaching) << "scan " << k;
  }
  // An implausible jump followed by a further small decrease still does not reach 2 qualifying steps.
  ObstacleAnalyzer b;
  b.update(make_scan(0, with_front(1.8f, 1.80f)));
  b.update(make_scan(1, with_front(1.8f, 0.50f)));  // -1.30 m in one scan: new reflector / spike
  EXPECT_NE(b.update(make_scan(2, with_front(1.8f, 0.44f))).approach, ApproachStatus::kApproaching);
}

// Invalid samples never create or continue an approach run.
TEST(Analysis, InvalidBreaksApproachRun) {
  ObstacleAnalyzer a;
  a.update(make_scan(0, with_front(1.8f, 1.6f)));
  a.update(make_scan(1, with_front(1.8f, 1.5f)));
  a.update(make_scan(2, with_front(1.8f, kInf)));
  EXPECT_NE(a.update(make_scan(3, with_front(1.8f, 1.4f))).approach, ApproachStatus::kApproaching);
}

// 17. Angular mismatch (geometry change) resets comparisons instead of mixing directions.
TEST(Analysis, GeometryChangeResets) {
  ObstacleAnalyzer a;
  a.update(make_scan(0, with_front(1.8f, 1.6f)));
  a.update(make_scan(1, with_front(1.8f, 1.5f)));
  auto shifted = make_scan(2, with_front(1.8f, 1.4f));
  shifted.angle_min += 5 * kDeg;
  auto r = a.update(shifted);
  EXPECT_EQ(r.reset_reason, "geometry_changed");
  EXPECT_EQ(r.approach, ApproachStatus::kUnknown);
  EXPECT_EQ(r.history_scans, 1u);
}

// 18. Communication loss: a data gap resets history, approach and risk.
TEST(Analysis, DataGapResets) {
  ObstacleAnalyzer a;
  a.update(make_scan(0, with_front(1.8f, 1.6f)));
  a.update(make_scan(1.3, with_front(1.8f, 1.5f)));
  auto r = a.update(make_scan(10.0, with_front(1.8f, 1.4f)));
  EXPECT_EQ(r.reset_reason, "data_gap");
  EXPECT_EQ(r.approach, ApproachStatus::kUnknown);
  EXPECT_EQ(r.history_scans, 1u);
  a.reset("connection DISCONNECTED");
  EXPECT_EQ(a.risk(), RiskLevel::kUnknown);
  EXPECT_TRUE(a.history().empty());
}

// 20. Ten-scan history: the 11th scan removes the oldest entry.
TEST(Analysis, HistoryKeepsTenScans) {
  ObstacleAnalyzer a;
  for (int k = 0; k < 10; ++k) a.update(make_scan(k, with_front(1.8f, 1.0f + 0.01f * k)));
  ASSERT_EQ(a.history().size(), 10u);
  EXPECT_DOUBLE_EQ(a.history().front().stamp_s, 0.0);
  auto r = a.update(make_scan(10, with_front(1.8f, 1.5f)));
  EXPECT_EQ(r.history_scans, 10u);
  ASSERT_EQ(a.history().size(), 10u);
  EXPECT_DOUBLE_EQ(a.history().front().stamp_s, 1.0);
  EXPECT_DOUBLE_EQ(a.history().back().stamp_s, 10.0);
  // Only valid points are stored.
  auto v = flat(kInf);
  v[2] = 0.7f;
  a.update(make_scan(11, v));
  EXPECT_EQ(a.history().back().points.size(), 1u);
}

TEST(Analysis, ToString) {
  EXPECT_STREQ(to_string(RiskLevel::kSafe), "SAFE");
  EXPECT_STREQ(to_string(RiskLevel::kWarning), "WARNING");
  EXPECT_STREQ(to_string(RiskLevel::kDanger), "DANGER");
  EXPECT_STREQ(to_string(RiskLevel::kUnknown), "UNKNOWN");
  EXPECT_STREQ(to_string(ApproachStatus::kApproaching), "APPROACHING");
  EXPECT_STREQ(to_string(ApproachStatus::kNotApproaching), "NOT_APPROACHING");
  EXPECT_STREQ(to_string(ApproachStatus::kUnknown), "UNKNOWN");
}
