#include "radar_ros2_pc/obstacle_analysis.hpp"

#include <cmath>
#include <limits>

namespace radar_ros2_pc {
namespace {
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

// 위험도의 "높고 낮음"을 숫자로: SAFE 0 < WARNING 1 < DANGER 2, UNKNOWN은 -1
int severity(RiskLevel level) {
  switch (level) {
    case RiskLevel::kSafe: return 0;
    case RiskLevel::kWarning: return 1;
    case RiskLevel::kDanger: return 2;
    default: return -1;
  }
}
}  // namespace

const char *to_string(RiskLevel level) {
  switch (level) {
    case RiskLevel::kSafe: return "SAFE";
    case RiskLevel::kWarning: return "WARNING";
    case RiskLevel::kDanger: return "DANGER";
    default: return "UNKNOWN";
  }
}

const char *to_string(ApproachStatus status) {
  switch (status) {
    case ApproachStatus::kApproaching: return "APPROACHING";
    case ApproachStatus::kNotApproaching: return "NOT_APPROACHING";
    default: return "UNKNOWN";
  }
}

bool is_valid_range(float range, double range_min, double range_max) {
  return std::isfinite(range) && range >= range_min && range <= range_max;
}

RiskLevel classify_distance(double distance_m, double danger_m, double warning_m) {
  if (distance_m <= danger_m) return RiskLevel::kDanger;
  if (distance_m <= warning_m) return RiskLevel::kWarning;
  return RiskLevel::kSafe;
}

// 분석기를 만들 때 기준값(params)을 받아 둡니다.
ObstacleAnalyzer::ObstacleAnalyzer(AnalysisParams params) : params_(params) {}

// 모든 판단 기록을 지우고 처음 상태로 되돌립니다. 이유는 다음 결과에 함께 실어 보냅니다.
void ObstacleAnalyzer::reset(const std::string &reason) {
  risk_ = RiskLevel::kUnknown;
  history_.clear();
  previous_range_.clear();
  streak_.clear();
  streak_start_.clear();
  scans_since_reset_ = 0;
  have_geometry_ = false;
  pending_reset_reason_ = reason;
  last_reset_reason_ = reason;
}

// 이번 스캔의 칸 수·시작 각·간격이 이전과 같은지 (다르면 방향별 비교가 의미 없음)
bool ObstacleAnalyzer::geometry_matches(const ScanInput &scan) const {
  return have_geometry_ && scan.ranges.size() == count_ &&
         std::fabs(scan.angle_min - angle_min_) < 1e-4 &&
         std::fabs(scan.angle_increment - angle_increment_) < 1e-4;
}

// 히스테리시스: 위험도가 올라갈 때는 즉시, 내려갈 때는 경계보다 0.05 m 더 멀어져야 내려감
RiskLevel ObstacleAnalyzer::apply_hysteresis(std::optional<double> min_distance) {
  if (!min_distance) {
    return RiskLevel::kUnknown;
  }
  const RiskLevel raw = classify_distance(*min_distance, params_.danger_distance_m, params_.warning_distance_m);
  if (risk_ == RiskLevel::kUnknown || severity(raw) >= severity(risk_)) {
    return raw;  // 위험도가 올라가는 경우(또는 첫 측정)는 바로 반영
  }
  // 내려가는 경우: 경계값에 hysteresis_m 을 더한 기준으로 다시 판정해서, 그래도 낮으면 그때 내림
  const RiskLevel relaxed = classify_distance(*min_distance, params_.danger_distance_m + params_.hysteresis_m,
                                              params_.warning_distance_m + params_.hysteresis_m);
  return severity(relaxed) < severity(risk_) ? relaxed : risk_;
}

// 스캔 1회를 분석하는 핵심 함수: 위험도 -> 접근 감지 -> 기록 저장 순서로 진행
AnalysisResult ObstacleAnalyzer::update(const ScanInput &scan) {
  // 통신 공백, 시각이 거꾸로 감, 각도 구성 변경이 있으면 이전 스캔과 비교할 수 없으므로 먼저 초기화
  if (have_geometry_) {
    const double gap = scan.stamp_s - last_stamp_s_;
    if (gap > params_.max_scan_gap_s) {
      reset("data_gap");
    } else if (gap < 0.0) {
      reset("time_jump");
    } else if (!geometry_matches(scan)) {
      reset("geometry_changed");
    }
  }
  if (!have_geometry_) {
    have_geometry_ = true;
    angle_min_ = scan.angle_min;
    angle_increment_ = scan.angle_increment;
    count_ = scan.ranges.size();
    previous_range_.assign(count_, kNaN);
    streak_.assign(count_, 0);
    streak_start_.assign(count_, kNaN);
  }
  last_stamp_s_ = scan.stamp_s;

  AnalysisResult result;
  result.reset_reason = pending_reset_reason_;
  pending_reset_reason_.clear();
  result.sample_count = static_cast<int>(scan.ranges.size());

  // 1단계: 유효한 칸만 골라 최소 거리와 그 방향을 찾고, 기록용 점도 모음
  HistoryScan entry{scan.stamp_s, {}};
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const float r = scan.ranges[i];
    if (!is_valid_range(r, scan.range_min, scan.range_max)) continue;
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    ++result.valid_count;
    entry.points.push_back({static_cast<int>(i), angle, r});
    if (!result.min_distance_m || r < *result.min_distance_m) {
      result.min_distance_m = r;
      result.min_angle_rad = angle;
      result.min_index = static_cast<int>(i);
    }
  }

  // 2단계: 위험도 판정 (단순 판정 값과 히스테리시스 적용 값을 둘 다 남김)
  result.raw_risk = result.min_distance_m
                        ? classify_distance(*result.min_distance_m, params_.danger_distance_m,
                                            params_.warning_distance_m)
                        : RiskLevel::kUnknown;
  risk_ = apply_hysteresis(result.min_distance_m);
  result.risk = risk_;

  // 3단계: 접근 감지. 방향마다 이전 스캔의 "같은 방향" 거리와 비교
  ++scans_since_reset_;
  for (std::size_t i = 0; i < count_; ++i) {
    const float cur = scan.ranges[i];
    const bool cur_valid = is_valid_range(cur, scan.range_min, scan.range_max);
    const float prev = previous_range_[i];
    if (cur_valid && std::isfinite(prev)) {
      ++result.compared_directions;
      const double decrease = prev - cur;
      if (decrease >= params_.approach_min_decrease_m && decrease <= params_.approach_max_decrease_m) {
        if (streak_[i] == 0) streak_start_[i] = prev;
        ++streak_[i];
      } else {
        streak_[i] = 0;  // 그대로이거나, 멀어지거나, 너무 조금 줄었거나, 비현실적으로 크게 줄면 연속 횟수 초기화
      }
    } else {
      streak_[i] = 0;  // 무효 칸은 "감소"로 치지 않고 연속 기록도 끊음
    }
    previous_range_[i] = cur_valid ? cur : kNaN;

    // 연속 감소 횟수가 기준(2회) 이상이면 접근 근거로 채택. 여러 방향이면 가장 많이 줄어든 방향을 고름
    if (streak_[i] >= params_.approach_consecutive) {
      const double change = static_cast<double>(cur) - streak_start_[i];
      if (!result.approach_evidence || change < result.approach_evidence->change_m) {
        result.approach_evidence = ApproachEvidence{static_cast<int>(i),
                                                    scan.angle_min + static_cast<double>(i) * scan.angle_increment,
                                                    streak_start_[i], cur, change, streak_[i]};
      }
    }
  }
  if (result.approach_evidence) {
    result.approach = ApproachStatus::kApproaching;
  } else if (scans_since_reset_ < static_cast<std::size_t>(params_.approach_consecutive) + 1 ||
             result.compared_directions == 0) {
    result.approach = ApproachStatus::kUnknown;  // 비교할 이전 데이터가 아직 부족함
  } else {
    result.approach = ApproachStatus::kNotApproaching;
  }

  // 4단계: 최근 10회 기록에 추가하고, 넘치면 가장 오래된 것부터 버림
  history_.push_back(std::move(entry));
  while (history_.size() > params_.history_size) {
    history_.pop_front();
  }
  result.history_scans = history_.size();
  return result;
}

}  // namespace radar_ros2_pc
