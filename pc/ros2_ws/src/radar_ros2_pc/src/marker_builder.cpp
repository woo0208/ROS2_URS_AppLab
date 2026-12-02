#include "radar_ros2_pc/marker_builder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <geometry_msgs/msg/point.hpp>

namespace radar_ros2_pc {
namespace {
using visualization_msgs::msg::Marker;

constexpr double kRadToDeg = 180.0 / M_PI;

// 빨강·초록·파랑·투명도로 색을 만듦 (각 0~1)
std_msgs::msg::ColorRGBA rgba(float r, float g, float b, float a) {
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

// (거리, 각도) -> 화면 좌표 (x, y). 각도 0 = 정면(+X), 양수 = 왼쪽(+Y)
geometry_msgs::msg::Point polar(double range, double angle, double z = 0.0) {
  geometry_msgs::msg::Point p;
  p.x = range * std::cos(angle);
  p.y = range * std::sin(angle);
  p.z = z;
  return p;
}

// 초 단위 숫자를 ROS의 시간 길이 형식으로 바꿈
builtin_interfaces::msg::Duration seconds(double s) {
  builtin_interfaces::msg::Duration d;
  d.sec = static_cast<int32_t>(std::floor(s));
  d.nanosec = static_cast<uint32_t>((s - std::floor(s)) * 1e9);
  return d;
}

// 모든 마커에 공통인 기본값(좌표계, 시각, 이름, 번호, 모양, 수명)을 채운 빈 마커를 만듦
Marker base(const MarkerStyle &style, const builtin_interfaces::msg::Time &stamp, const char *ns, int id,
            int type, double lifetime_s) {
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

// 고정 배경을 그림: 0.5 m 빨간 호, 1.0 m 노란 호, 2.0 m 회색 호, 시야 양 끝선, "2.0 m" 글자, 센서 몸체(파란 상자)
void add_zones(visualization_msgs::msg::MarkerArray &out, const MarkerStyle &style,
               const builtin_interfaces::msg::Time &stamp) {
  struct Arc {
    double r;
    std_msgs::msg::ColorRGBA color;
  };
  const Arc arcs[] = {{style.danger_m, rgba(1.0f, 0.15f, 0.1f, 0.7f)},
                      {style.warning_m, rgba(1.0f, 0.85f, 0.1f, 0.7f)},
                      {style.range_max_m, rgba(0.6f, 0.6f, 0.6f, 0.5f)}};
  int id = 0;
  for (const auto &arc : arcs) {
    Marker m = base(style, stamp, ns::kZones, id++, Marker::LINE_STRIP, 0.0);
    m.scale.x = 0.012;
    m.color = arc.color;
    const int steps = 40;
    for (int i = 0; i <= steps; ++i) {
      const double a = style.fov_min_rad + (style.fov_max_rad - style.fov_min_rad) * i / steps;
      m.points.push_back(polar(arc.r, a));
    }
    out.markers.push_back(m);
  }
  Marker edges = base(style, stamp, ns::kZones, id++, Marker::LINE_LIST, 0.0);
  edges.scale.x = 0.008;
  edges.color = rgba(0.6f, 0.6f, 0.6f, 0.5f);
  for (double a : {style.fov_min_rad, style.fov_max_rad}) {
    edges.points.push_back(polar(0.0, a));
    edges.points.push_back(polar(style.range_max_m, a));
  }
  out.markers.push_back(edges);

  Marker labels = base(style, stamp, ns::kZones, id++, Marker::TEXT_VIEW_FACING, 0.0);
  labels.scale.z = 0.06;
  labels.color = rgba(0.85f, 0.85f, 0.85f, 0.9f);
  labels.pose.position = polar(style.range_max_m + 0.12, 0.0);
  char text[64];
  std::snprintf(text, sizeof(text), "%.1f m", style.range_max_m);
  labels.text = text;
  out.markers.push_back(labels);

  Marker sensor = base(style, stamp, ns::kZones, id++, Marker::CUBE, 0.0);
  sensor.scale.x = 0.05;
  sensor.scale.y = 0.10;
  sensor.scale.z = 0.04;
  sensor.color = rgba(0.3f, 0.6f, 1.0f, 1.0f);
  out.markers.push_back(sensor);
}

}  // namespace

std_msgs::msg::ColorRGBA risk_color(RiskLevel level, float alpha) {
  switch (level) {
    case RiskLevel::kSafe: return rgba(0.1f, 0.85f, 0.2f, alpha);
    case RiskLevel::kWarning: return rgba(1.0f, 0.85f, 0.0f, alpha);
    case RiskLevel::kDanger: return rgba(1.0f, 0.1f, 0.1f, alpha);
    default: return rgba(0.55f, 0.55f, 0.55f, alpha);
  }
}

// 스캔 1회분의 화면을 모두 만듦: 배경 -> 광선 -> 현재 점 -> 기록 -> 최근접 점 -> 접근 화살표 -> 상태 글자
visualization_msgs::msg::MarkerArray build_scan_markers(const AnalysisResult &result, const ScanInput &scan,
                                                        const std::deque<HistoryScan> &history,
                                                        const MarkerStyle &style, const StatusInfo &status,
                                                        const builtin_interfaces::msg::Time &stamp) {
  visualization_msgs::msg::MarkerArray out;
  add_zones(out, style, stamp);
  const double life = style.lifetime_s;

  // 광선: 칸마다 센서에서 측정점까지 선을 긋고, 그 거리 구역 색으로 칠함. 측정 실패 방향은 옅은 회색
  Marker rays = base(style, stamp, ns::kRays, 0, Marker::LINE_LIST, life);
  rays.scale.x = 0.01;
  // 현재 스캔의 측정점 (거리 구역별 초록/노랑/빨강)
  Marker current = base(style, stamp, ns::kCurrent, 0, Marker::SPHERE_LIST, life);
  current.scale.x = current.scale.y = current.scale.z = style.point_size_m;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const float r = scan.ranges[i];
    const bool valid = is_valid_range(r, scan.range_min, scan.range_max);
    const auto zone = valid ? classify_distance(r, style.danger_m, style.warning_m) : RiskLevel::kUnknown;
    const auto color = valid ? risk_color(zone, 0.8f) : risk_color(RiskLevel::kUnknown, 0.25f);
    rays.points.push_back(polar(0.0, angle));
    rays.points.push_back(polar(valid ? r : style.range_max_m, angle));
    rays.colors.push_back(color);
    rays.colors.push_back(color);
    if (valid) {
      current.points.push_back(polar(r, angle, 0.01));
      current.colors.push_back(risk_color(zone, 1.0f));
    }
  }
  out.markers.push_back(rays);
  if (current.points.empty()) current.action = Marker::DELETE;
  out.markers.push_back(current);

  // 기록: 이전 스캔들을 파란 점으로, 오래될수록 더 투명하게 그림.
  // 가장 최근(history.back())은 위에서 현재 점으로 이미 그렸으므로 여기서는 1~N-1번째 이전 스캔만 그림.
  // 쓰지 않는 번호는 삭제 명령을 보내서, 11번째 스캔이 오면 가장 오래된 점이 화면에서 실제로 사라지게 함.
  const std::size_t max_slots = 16;
  const std::size_t n = history.size();
  for (std::size_t age = 1; age < max_slots; ++age) {
    Marker h = base(style, stamp, ns::kHistory, static_cast<int>(age), Marker::SPHERE_LIST, life);
    if (age < n) {
      const auto &past = history[n - 1 - age];
      const float alpha = static_cast<float>(0.75 * (1.0 - static_cast<double>(age) / static_cast<double>(n)));
      h.scale.x = h.scale.y = h.scale.z = style.point_size_m * 0.7;
      h.color = rgba(0.35f, 0.65f, 1.0f, std::max(0.08f, alpha));
      for (const auto &p : past.points) h.points.push_back(polar(p.range_m, p.angle_rad));
    }
    if (h.points.empty()) h.action = Marker::DELETE;
    out.markers.push_back(h);
  }

  // 가장 가까운 장애물: 큰 구, 현재 위험도 색. 유효한 칸이 없으면 삭제
  Marker nearest = base(style, stamp, ns::kNearest, 0, Marker::SPHERE, life);
  if (result.min_distance_m && result.min_angle_rad) {
    nearest.pose.position = polar(*result.min_distance_m, *result.min_angle_rad, 0.02);
    nearest.scale.x = nearest.scale.y = nearest.scale.z = 0.14;
    nearest.color = risk_color(result.risk, 0.9f);
  } else {
    nearest.action = Marker::DELETE;
  }
  out.markers.push_back(nearest);

  // 접근 화살표: APPROACHING 방향에 자홍색 화살표. 접근이 아니면 삭제
  Marker arrow = base(style, stamp, ns::kApproach, 0, Marker::ARROW, life);
  if (result.approach == ApproachStatus::kApproaching && result.approach_evidence) {
    const auto &ev = *result.approach_evidence;
    arrow.points.push_back(polar(ev.latest_m + 0.35, ev.angle_rad, 0.05));
    arrow.points.push_back(polar(ev.latest_m + 0.05, ev.angle_rad, 0.05));
    arrow.scale.x = 0.04;  // 화살표 몸통 굵기
    arrow.scale.y = 0.09;  // 화살촉 폭
    arrow.scale.z = 0.08;  // 화살촉 길이
    arrow.color = rgba(1.0f, 0.3f, 1.0f, 1.0f);
  } else {
    arrow.action = Marker::DELETE;
  }
  out.markers.push_back(arrow);

  // 상태 글자 3줄: (1) 위험도·최소 거리·각도 (2) 접근 상태 (3) 유효 칸 수·기록 수·스캔 번호·연결 상태
  Marker text = base(style, stamp, ns::kStatus, 0, Marker::TEXT_VIEW_FACING, life);
  text.pose.position.x = -0.35;
  text.pose.position.y = 0.0;
  text.pose.position.z = 0.3;
  text.scale.z = 0.09;
  text.color = risk_color(result.risk, 1.0f);
  char buf[256];
  std::string line1;
  if (result.min_distance_m && result.min_angle_rad) {
    std::snprintf(buf, sizeof(buf), "%s  %.2f m @ %+.0f deg", to_string(result.risk), *result.min_distance_m,
                  *result.min_angle_rad * kRadToDeg);
  } else {
    std::snprintf(buf, sizeof(buf), "%s  no valid echo", to_string(result.risk));
  }
  line1 = buf;
  std::string line2;
  if (result.approach == ApproachStatus::kApproaching && result.approach_evidence) {
    std::snprintf(buf, sizeof(buf), "APPROACHING %+.0f deg  %+.2f m in %d scans",
                  result.approach_evidence->angle_rad * kRadToDeg, result.approach_evidence->change_m,
                  result.approach_evidence->consecutive);
    line2 = buf;
  } else {
    line2 = std::string("approach: ") + to_string(result.approach);
  }
  std::snprintf(buf, sizeof(buf), "valid %d/%d  history %zu  scan %s  link %s", result.valid_count,
                result.sample_count, result.history_scans, status.scan_id.empty() ? "?" : status.scan_id.c_str(),
                status.connection.c_str());
  text.text = line1 + "\n" + line2 + "\n" + buf;
  out.markers.push_back(text);
  return out;
}

// 데이터가 끊겼을 때의 화면: 모두 지우고(DELETEALL) 배경과 회색 "UNKNOWN NO DATA (이유)" 글자만 그림
visualization_msgs::msg::MarkerArray build_expired_markers(const MarkerStyle &style, const std::string &reason,
                                                           const builtin_interfaces::msg::Time &stamp) {
  visualization_msgs::msg::MarkerArray out;
  Marker clear;
  clear.header.frame_id = style.frame_id;
  clear.header.stamp = stamp;
  clear.action = Marker::DELETEALL;
  out.markers.push_back(clear);
  add_zones(out, style, stamp);
  Marker text = base(style, stamp, ns::kStatus, 0, Marker::TEXT_VIEW_FACING, 0.0);
  text.pose.position.x = -0.35;
  text.pose.position.z = 0.3;
  text.scale.z = 0.09;
  text.color = risk_color(RiskLevel::kUnknown, 1.0f);
  text.text = "UNKNOWN  NO DATA\n(" + reason + ")";
  out.markers.push_back(text);
  return out;
}

}  // namespace radar_ros2_pc
