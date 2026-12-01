// ROS-independent obstacle analysis: distance risk with hysteresis, per-direction approach
// detection and the rolling 10-scan history. Unit-tested in test/test_obstacle_analysis.cpp.
#pragma once

#include <cstddef>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace radar_ros2_pc {

enum class RiskLevel { kSafe, kWarning, kDanger, kUnknown };
enum class ApproachStatus { kApproaching, kNotApproaching, kUnknown };

const char *to_string(RiskLevel level);
const char *to_string(ApproachStatus status);

struct AnalysisParams {
  double danger_distance_m = 0.50;      // d <= danger  -> DANGER
  double warning_distance_m = 1.00;     // d <= warning -> WARNING, else SAFE
  double hysteresis_m = 0.05;           // extra clearance needed before the level is lowered
  double approach_min_decrease_m = 0.05;  // per scan-to-scan step, same direction
  double approach_max_decrease_m = 0.75;  // larger jumps are treated as a new reflector/spike
  int approach_consecutive = 2;         // qualifying decreases in a row needed for APPROACHING
  std::size_t history_size = 10;        // scans kept for visualization
  double max_scan_gap_s = 4.0;          // larger gaps reset the analysis (communication loss)
};

// One LaserScan worth of input, in the sensor frame. Invalid slots are non-finite or outside
// [range_min, range_max]; they never contribute a distance (never treated as zero).
struct ScanInput {
  double stamp_s = 0.0;
  double angle_min = 0.0;
  double angle_increment = 0.0;
  double range_min = 0.02;
  double range_max = 2.0;
  std::vector<float> ranges;
};

struct ApproachEvidence {
  int sample_index = -1;
  double angle_rad = 0.0;
  double start_m = 0.0;   // distance at the beginning of the decreasing run
  double latest_m = 0.0;  // distance in the current scan
  double change_m = 0.0;  // latest - start (negative while approaching)
  int consecutive = 0;
};

struct HistoryPoint {
  int sample_index;
  double angle_rad;
  double range_m;
};

struct HistoryScan {
  double stamp_s;
  std::vector<HistoryPoint> points;  // valid samples only
};

struct AnalysisResult {
  RiskLevel risk = RiskLevel::kUnknown;      // after hysteresis
  RiskLevel raw_risk = RiskLevel::kUnknown;  // plain threshold classification
  std::optional<double> min_distance_m;
  std::optional<double> min_angle_rad;
  int min_index = -1;
  int valid_count = 0;
  int sample_count = 0;
  ApproachStatus approach = ApproachStatus::kUnknown;
  std::optional<ApproachEvidence> approach_evidence;
  int compared_directions = 0;  // directions valid in both this and the previous scan
  std::size_t history_scans = 0;
  std::string reset_reason;     // non-empty if the history was reset before this scan
};

bool is_valid_range(float range, double range_min, double range_max);
RiskLevel classify_distance(double distance_m, double danger_m, double warning_m);

class ObstacleAnalyzer {
public:
  explicit ObstacleAnalyzer(AnalysisParams params = {});

  AnalysisResult update(const ScanInput &scan);
  void reset(const std::string &reason);

  const std::deque<HistoryScan> &history() const { return history_; }
  RiskLevel risk() const { return risk_; }
  const AnalysisParams &params() const { return params_; }
  const std::string &last_reset_reason() const { return last_reset_reason_; }

private:
  RiskLevel apply_hysteresis(std::optional<double> min_distance);
  bool geometry_matches(const ScanInput &scan) const;

  AnalysisParams params_;
  RiskLevel risk_ = RiskLevel::kUnknown;
  std::deque<HistoryScan> history_;
  // Approach state, one entry per direction (sample index).
  std::vector<float> previous_range_;  // NaN where the previous scan was invalid
  std::vector<int> streak_;
  std::vector<float> streak_start_;
  std::size_t scans_since_reset_ = 0;
  bool have_geometry_ = false;
  double last_stamp_s_ = 0.0;
  double angle_min_ = 0.0;
  double angle_increment_ = 0.0;
  std::size_t count_ = 0;
  std::string pending_reset_reason_;
  std::string last_reset_reason_;
};

}  // namespace radar_ros2_pc
