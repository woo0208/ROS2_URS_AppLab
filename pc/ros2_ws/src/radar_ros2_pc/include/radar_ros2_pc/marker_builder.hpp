// RViz2 화면에 그릴 도형(마커)들을 만드는 부품.
// 경계선 호(0.5 m / 1.0 m / 2.0 m), 현재 측정점, 점점 옅어지는 최근 10회 기록,
// 가장 가까운 장애물, 접근 화살표, 상태 글자를 만듭니다.
#pragma once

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
  double lifetime_s = 3.0;     // 이 시간 안에 새 데이터가 안 오면 RViz에서 저절로 사라짐 (오래된 화면 방지)
  double range_max_m = 2.0;     // 최대 측정 거리 (회색 호)
  double fov_min_rad = -1.309;  // 시야 왼쪽 끝 -75도 (라디안)
  double fov_max_rad = 1.309;   // 시야 오른쪽 끝 +75도 (라디안)
  double danger_m = 0.5;        // 빨간 호 위치
  double warning_m = 1.0;       // 노란 호 위치
  double point_size_m = 0.06;   // 점 크기 (m)
};

// 마커 묶음 이름 (시험 코드와 RViz 설정에서도 같은 이름을 씀).
namespace ns {
constexpr const char *kZones = "zones";
constexpr const char *kRays = "rays";
constexpr const char *kCurrent = "current_points";
constexpr const char *kHistory = "history";
constexpr const char *kNearest = "nearest";
constexpr const char *kApproach = "approach";
constexpr const char *kStatus = "status";
}  // namespace ns

// 위험도별 색: SAFE 초록, WARNING 노랑, DANGER 빨강, UNKNOWN 회색
std_msgs::msg::ColorRGBA risk_color(RiskLevel level, float alpha = 1.0f);

// 상태 글자에 함께 표시할 정보
struct StatusInfo {
  std::string connection = "UNKNOWN";  // 연결 상태 (CONNECTED 등)
  std::string scan_id;  // 스캔 번호 (모르면 빈 문자열)
};

// 새 스캔을 받을 때마다 화면 전체 마커를 만듭니다.
visualization_msgs::msg::MarkerArray build_scan_markers(const AnalysisResult &result, const ScanInput &scan,
                                                        const std::deque<HistoryScan> &history,
                                                        const MarkerStyle &style, const StatusInfo &status,
                                                        const builtin_interfaces::msg::Time &stamp);

// 데이터가 끊겼을 때 보냄: 화면을 모두 지우고(DELETEALL), 경계선과 회색 "NO DATA" 글자만 다시 그림.
visualization_msgs::msg::MarkerArray build_expired_markers(const MarkerStyle &style, const std::string &reason,
                                                           const builtin_interfaces::msg::Time &stamp);

}  // namespace radar_ros2_pc
