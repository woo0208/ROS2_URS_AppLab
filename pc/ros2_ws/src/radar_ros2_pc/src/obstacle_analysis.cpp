#include "radar_ros2_pc/obstacle_analysis.hpp"

#include <cmath>
#include <limits>

namespace radar_ros2_pc {
namespace {
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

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

ObstacleAnalyzer::ObstacleAnalyzer(AnalysisParams params) : params_(params) {}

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

bool ObstacleAnalyzer::geometry_matches(const ScanInput &scan) const {
  return have_geometry_ && scan.ranges.size() == count_ &&
         std::fabs(scan.angle_min - angle_min_) < 1e-4 &&
         std::fabs(scan.angle_increment - angle_increment_) < 1e-4;
}

RiskLevel ObstacleAnalyzer::apply_hysteresis(std::optional<double> min_distance) {
  if (!min_distance) {
    return RiskLevel::kUnknown;
  }
  const RiskLevel raw = classify_distance(*min_distance, params_.danger_distance_m, params_.warning_distance_m);
  if (risk_ == RiskLevel::kUnknown || severity(raw) >= severity(risk_)) {
    return raw;  // escalation (or first valid reading) is immediate
  }
  // De-escalation needs the distance to clear the boundary by hysteresis_m.
  const RiskLevel relaxed = classify_distance(*min_distance, params_.danger_distance_m + params_.hysteresis_m,
                                              params_.warning_distance_m + params_.hysteresis_m);
  return severity(relaxed) < severity(risk_) ? relaxed : risk_;
}

AnalysisResult ObstacleAnalyzer::update(const ScanInput &scan) {
  // Communication gaps, clock jumps and geometry changes invalidate scan-to-scan comparisons.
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

  result.raw_risk = result.min_distance_m
                        ? classify_distance(*result.min_distance_m, params_.danger_distance_m,
                                            params_.warning_distance_m)
                        : RiskLevel::kUnknown;
  risk_ = apply_hysteresis(result.min_distance_m);
  result.risk = risk_;

  // Approach: compare each direction with the same direction in the previous scan.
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
        streak_[i] = 0;  // stationary, receding, below threshold or an implausible jump
      }
    } else {
      streak_[i] = 0;  // invalid samples never count as a decrease and break the run
    }
    previous_range_[i] = cur_valid ? cur : kNaN;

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
    result.approach = ApproachStatus::kUnknown;  // not enough comparable history
  } else {
    result.approach = ApproachStatus::kNotApproaching;
  }

  history_.push_back(std::move(entry));
  while (history_.size() > params_.history_size) {
    history_.pop_front();
  }
  result.history_scans = history_.size();
  return result;
}

}  // namespace radar_ros2_pc
