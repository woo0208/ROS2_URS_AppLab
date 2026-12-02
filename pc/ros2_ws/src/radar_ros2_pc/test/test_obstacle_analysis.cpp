// ROS 없이 동작하는 분석 핵심 부품의 단위 시험.
// 번호는 docs/TEST_REPORT.md 의 "필수 가상 시험 항목" 번호와 같습니다.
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

// 1/2번. 정상 스캔, 모든 칸 유효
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

// 3번. 일부 무효: 무효 칸은 건너뛰고, 절대 0 m로 취급하지 않음
TEST(Analysis, SomeInvalidIgnored) {
  ObstacleAnalyzer a;
  auto v = flat(1.5f);
  v[0] = kInf;
  v[3] = kNaN;
  v[9] = -kInf;
  v[10] = 0.0f;  // 최소 거리보다 작음 -> 무효
  auto r = a.update(make_scan(0, v));
  EXPECT_EQ(r.valid_count, 7);
  ASSERT_TRUE(r.min_distance_m);
  EXPECT_NEAR(*r.min_distance_m, 1.5, 1e-6);
  EXPECT_EQ(r.risk, RiskLevel::kSafe);
}

// 4/12번. 모두 무효 -> UNKNOWN, 최소 거리 없음
TEST(Analysis, AllInvalidUnknown) {
  ObstacleAnalyzer a;
  auto r = a.update(make_scan(0, flat(kInf)));
  EXPECT_EQ(r.valid_count, 0);
  EXPECT_FALSE(r.min_distance_m.has_value());
  EXPECT_EQ(r.risk, RiskLevel::kUnknown);
  EXPECT_EQ(r.approach, ApproachStatus::kUnknown);
  // 직전에 DANGER였어도 유효한 값이 하나도 없으면 UNKNOWN이 되어야 함
  a.update(make_scan(1, with_front(1.8f, 0.3f)));
  EXPECT_EQ(a.update(make_scan(2, flat(kNaN))).risk, RiskLevel::kUnknown);
}

// 9/10/11번. 경계값 (경계값과 같으면 더 위험한 쪽으로 판정)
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

// 13번. 히스테리시스: 위험도 상승은 즉시, 하강은 경계 + 0.05 m를 넘어야 함
TEST(Analysis, Hysteresis) {
  ObstacleAnalyzer a;
  double t = 0;
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.60f))).risk, RiskLevel::kWarning);
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.48f))).risk, RiskLevel::kDanger);
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.52f))).risk, RiskLevel::kDanger);  // 단순 판정은 WARNING이지만 DANGER 유지
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.545f))).risk, RiskLevel::kDanger);  // 아직 여유 거리(0.55 m) 안쪽
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.56f))).risk, RiskLevel::kWarning);
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 1.02f))).risk, RiskLevel::kWarning);  // 단순 판정은 SAFE지만 WARNING 유지
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 1.06f))).risk, RiskLevel::kSafe);
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 0.99f))).risk, RiskLevel::kWarning);
  // DANGER에서 한 번에 멀리 떨어진 경우
  a.update(make_scan(t++, with_front(1.8f, 0.30f)));
  EXPECT_EQ(a.update(make_scan(t++, with_front(1.8f, 1.50f))).risk, RiskLevel::kSafe);
}

// 14번. 접근: 같은 방향에서 인정되는 감소가 연속 2번
TEST(Analysis, Approaching) {
  ObstacleAnalyzer a;
  auto r1 = a.update(make_scan(0.0, with_front(1.8f, 1.60f)));
  EXPECT_EQ(r1.approach, ApproachStatus::kUnknown);  // 이전 스캔 없음
  auto r2 = a.update(make_scan(1.3, with_front(1.8f, 1.48f)));
  EXPECT_EQ(r2.approach, ApproachStatus::kUnknown);  // 감소 1번, 아직 판단하기에 기록 부족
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
  // 물체가 멈추면 -> 더 이상 접근 아님
  EXPECT_EQ(a.update(make_scan(5.2, with_front(1.8f, 1.24f))).approach, ApproachStatus::kNotApproaching);
}

// 15번. 정지한 장애물 -> 기록이 충분해지면 NOT_APPROACHING
TEST(Analysis, Stationary) {
  ObstacleAnalyzer a;
  AnalysisResult r;
  for (int k = 0; k < 6; ++k) r = a.update(make_scan(k * 1.3, with_front(1.8f, 0.90f)));
  EXPECT_EQ(r.approach, ApproachStatus::kNotApproaching);
  EXPECT_EQ(r.risk, RiskLevel::kWarning);
}

// 16번. 측정 잡음: ±2 cm 흔들림과 한 번 튀는 값은 접근이 아님
TEST(Analysis, NoiseAndIsolatedSpikeRejected) {
  ObstacleAnalyzer a;
  const float seq[] = {1.20f, 1.18f, 1.21f, 1.19f, 0.80f, 1.20f, 1.22f, 1.18f, 1.20f};
  for (int k = 0; k < 9; ++k) {
    auto r = a.update(make_scan(k * 1.3, with_front(1.8f, seq[k])));
    EXPECT_NE(r.approach, ApproachStatus::kApproaching) << "scan " << k;
  }
  // 비현실적으로 크게 줄어든 뒤 조금 더 줄어도, 인정되는 감소 2번이 되지 않아야 함
  ObstacleAnalyzer b;
  b.update(make_scan(0, with_front(1.8f, 1.80f)));
  b.update(make_scan(1, with_front(1.8f, 0.50f)));  // 한 스캔에 -1.30 m: 다른 반사면이거나 튄 값
  EXPECT_NE(b.update(make_scan(2, with_front(1.8f, 0.44f))).approach, ApproachStatus::kApproaching);
}

// 무효 칸은 접근 연속 기록을 만들지도, 이어 가지도 않음
TEST(Analysis, InvalidBreaksApproachRun) {
  ObstacleAnalyzer a;
  a.update(make_scan(0, with_front(1.8f, 1.6f)));
  a.update(make_scan(1, with_front(1.8f, 1.5f)));
  a.update(make_scan(2, with_front(1.8f, kInf)));
  EXPECT_NE(a.update(make_scan(3, with_front(1.8f, 1.4f))).approach, ApproachStatus::kApproaching);
}

// 17번. 각도 구성이 바뀌면 다른 방향끼리 섞어 비교하지 않고 초기화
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

// 18번. 통신 끊김: 데이터 공백이 생기면 기록·접근·위험도를 초기화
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

// 20번. 최근 10회 기록: 11번째 스캔이 오면 가장 오래된 것이 빠짐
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
  // 유효한 점만 저장됨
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
