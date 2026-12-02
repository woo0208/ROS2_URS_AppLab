// 장애물 분석 부품 (ROS 없이도 동작하는 순수 C++).
//   - 거리 기반 위험도 판단 (경계에서 깜빡이지 않도록 히스테리시스 적용)
//   - 방향별 접근 감지 (같은 방향에서 거리가 연속으로 줄어드는지)
//   - 최근 10회 스캔 기록
// ROS와 분리했기 때문에 test/test_obstacle_analysis.cpp 에서 ROS 없이 단위 시험할 수 있습니다.
#pragma once

#include <cstddef>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace radar_ros2_pc {

// 위험도: 안전 / 경고 / 위험 / 알 수 없음(유효한 측정값이 없을 때)
enum class RiskLevel { kSafe, kWarning, kDanger, kUnknown };
// 접근 상태: 다가오는 중 / 다가오지 않음 / 알 수 없음(비교할 이전 데이터가 부족할 때)
enum class ApproachStatus { kApproaching, kNotApproaching, kUnknown };

// 상태를 "SAFE", "APPROACHING" 같은 글자로 바꿉니다 (토픽·CSV·화면 표시용).
const char *to_string(RiskLevel level);
const char *to_string(ApproachStatus status);

// 분석에 쓰는 기준값들. 모두 config/radar_pc.yaml 에서 바꿀 수 있습니다.
struct AnalysisParams {
  double danger_distance_m = 0.50;      // 최소 거리가 0.50 m 이하 -> DANGER(위험)
  double warning_distance_m = 1.00;     // 1.00 m 이하 -> WARNING(경고), 그보다 멀면 SAFE(안전)
  double hysteresis_m = 0.05;           // 위험도를 낮출 때는 경계보다 0.05 m 더 멀어져야 함 (깜빡임 방지)
  double approach_min_decrease_m = 0.05;  // 같은 방향에서 스캔 1회 사이 최소 이만큼 줄어야 "감소"로 인정
  double approach_max_decrease_m = 0.75;  // 이보다 크게 줄면 실제 이동이 아니라 튄 값/다른 반사면으로 봄
  int approach_consecutive = 2;         // "감소"가 연속 몇 번 나와야 APPROACHING(접근)으로 판단할지
  std::size_t history_size = 10;        // 화면에 겹쳐 보여 줄 최근 스캔 수
  double max_scan_gap_s = 4.0;          // 스캔 사이가 이보다 길면 통신 끊김으로 보고 분석을 처음부터 다시 시작
};

// 분석기에 넣는 스캔 1회분 데이터 (LaserScan 1개와 같은 내용, 센서 기준 좌표).
// 무한대/NaN이거나 [range_min, range_max] 범위 밖인 칸은 무효이며, 절대 거리 0으로 취급하지 않습니다.
struct ScanInput {
  double stamp_s = 0.0;          // 스캔 시각(초)
  double angle_min = 0.0;        // 첫 칸의 각도(라디안)
  double angle_increment = 0.0;  // 칸 사이 각도 간격(라디안)
  double range_min = 0.02;
  double range_max = 2.0;
  std::vector<float> ranges;     // 칸별 거리(m)
};

// APPROACHING으로 판단한 "근거": 어느 방향에서 얼마나 줄었는지
struct ApproachEvidence {
  int sample_index = -1;
  double angle_rad = 0.0;
  double start_m = 0.0;   // 줄어들기 시작했을 때의 거리
  double latest_m = 0.0;  // 이번 스캔의 거리
  double change_m = 0.0;  // 변화량 = 현재 - 시작 (다가오면 음수)
  int consecutive = 0;
};

// 기록용 점 1개 (몇 번째 칸, 각도, 거리)
struct HistoryPoint {
  int sample_index;
  double angle_rad;
  double range_m;
};

// 기록용 스캔 1회분 (화면에 옅은 파란 점으로 그려짐)
struct HistoryScan {
  double stamp_s;
  std::vector<HistoryPoint> points;  // 유효한 칸만 저장
};

// 스캔 1회를 분석한 결과
struct AnalysisResult {
  RiskLevel risk = RiskLevel::kUnknown;      // 히스테리시스까지 적용한 최종 위험도
  RiskLevel raw_risk = RiskLevel::kUnknown;  // 경계값만으로 단순 판정한 위험도 (비교·기록용)
  std::optional<double> min_distance_m;  // 유효한 거리 중 최솟값 (없으면 비어 있음)
  std::optional<double> min_angle_rad;
  int min_index = -1;
  int valid_count = 0;
  int sample_count = 0;
  ApproachStatus approach = ApproachStatus::kUnknown;
  std::optional<ApproachEvidence> approach_evidence;
  int compared_directions = 0;  // 이번과 이전 스캔 모두 유효해서 비교할 수 있었던 방향 수
  std::size_t history_scans = 0;
  std::string reset_reason;     // 이번 스캔 직전에 분석이 초기화됐다면 그 이유
};

// 유효한 거리인지: 유한한 값이면서 [range_min, range_max] 안에 있어야 함
bool is_valid_range(float range, double range_min, double range_max);
// 거리 하나를 경계값으로 DANGER / WARNING / SAFE 중 하나로 분류
RiskLevel classify_distance(double distance_m, double danger_m, double warning_m);

// 스캔이 올 때마다 update()를 부르면 위험도·접근·기록을 갱신해 주는 분석기
class ObstacleAnalyzer {
public:
  explicit ObstacleAnalyzer(AnalysisParams params = {});

  // 새 스캔 1회를 분석합니다. 통신 공백·시각 역행·각도 구성 변경이 있으면 먼저 자동으로 초기화합니다.
  AnalysisResult update(const ScanInput &scan);
  // 지금까지의 기록과 접근 판단을 모두 지우고 처음부터 다시 시작합니다 (reason은 기록용 이유).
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
  // 접근 판단용 상태. 방향(칸)마다 하나씩 저장.
  std::vector<float> previous_range_;  // 이전 스캔의 거리 (무효였으면 NaN)
  std::vector<int> streak_;            // 연속 "감소" 횟수
  std::vector<float> streak_start_;    // 연속 감소가 시작될 때의 거리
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
