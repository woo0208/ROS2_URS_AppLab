// obstacle_monitor: subscribes to /scan and the board radar_node's per-scan metadata (/radar/scan_info)
// and computes risk and approach, publishes RViz markers and alert topics, and logs raw + summary CSV.

#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "radar_ros2_pc/csv_writer.hpp"
#include "radar_ros2_pc/marker_builder.hpp"
#include "radar_ros2_pc/obstacle_analysis.hpp"

namespace radar_ros2_pc {
namespace {
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;
using sensor_msgs::msg::LaserScan;

constexpr double kRadToDeg = 180.0 / M_PI;

// 원본 CSV의 열 이름 (측정 칸 1개당 1줄)
const std::vector<std::string> kRawHeader = {
    "scan_id", "timestamp", "ros_stamp_ns", "session_id", "sample_index", "angle_deg", "distance_mm",
    "valid", "failure_reason", "echo_us", "minimum_distance_m", "risk_level", "approach_status",
    "connection_status"};
// 요약 CSV의 열 이름 (스캔 1회당 1줄 + 데이터 끊김 기록)
const std::vector<std::string> kSummaryHeader = {
    "scan_id", "timestamp", "ros_stamp_ns", "session_id", "mcu_scan_id", "complete", "sample_count",
    "valid_count", "minimum_distance_m", "minimum_angle_deg", "risk_level", "raw_risk_level",
    "approach_status", "approach_angle_deg", "approach_change_m", "approach_consecutive_scans",
    "history_scans", "connection_status", "event"};

// ROS 시각 -> 나노초 정수
int64_t to_ns(const builtin_interfaces::msg::Time &t) {
  return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
}

// 나노초 시각 -> "2026-12-01T12:00:00.123Z" 같은 사람이 읽는 시각 (UTC)
std::string iso_utc(int64_t ns) {
  const std::time_t sec = static_cast<std::time_t>(ns / 1000000000LL);
  std::tm tm{};
  gmtime_r(&sec, &tm);
  char buf[40];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &tm);
  char out[48];
  std::snprintf(out, sizeof(out), "%s.%03dZ", buf, static_cast<int>((ns / 1000000LL) % 1000));
  return out;
}

// 숫자를 소수점 digits 자리 글자로
std::string fixed(double v, int digits) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.*f", digits, v);
  return buf;
}

// "a,b,c" 를 구분자로 잘라 목록으로 (빈 칸도 유지)
std::vector<std::string> split(const std::string &s, char sep) {
  std::vector<std::string> out;
  std::string item;
  std::istringstream in(s);
  while (std::getline(in, item, sep)) out.push_back(item);
  if (!s.empty() && s.back() == sep) out.emplace_back();
  return out;
}

// 부가 정보가 없을 때, 거리값 모양(NaN/무한대/범위 밖)만 보고 실패 이유를 추정
std::string derived_failure(float r, double range_min, double range_max) {
  if (is_valid_range(r, range_min, range_max)) return "";
  if (std::isnan(r)) return "invalid";
  if (std::isinf(r)) return r > 0 ? "no_return" : "too_near";
  return r < range_min ? "too_near" : "too_far";
}

// /radar/scan_info 로 받은 부가 정보 (이름 -> 값)
struct ScanInfo {
  std::map<std::string, std::string> values;
  std::string get(const std::string &key) const {
    auto it = values.find(key);
    return it == values.end() ? "" : it->second;
  }
};

// 부가 정보가 아직 도착하지 않아 CSV 기록을 잠시 미뤄 둔 스캔
struct PendingRecord {
  int64_t stamp_ns;
  rclcpp::Time received;
  ScanInput scan;
  AnalysisResult result;
  std::string connection;
};
}  // namespace

class ObstacleMonitor : public rclcpp::Node {
public:
  // 노드 시작: 파라미터 읽기 -> 잘못된 설정 확인 -> CSV 파일 생성 -> 토픽 발행/구독 등록 -> 0.2초 타이머 시작
  ObstacleMonitor() : Node("obstacle_monitor") {
    AnalysisParams p;
    p.danger_distance_m = declare_parameter("danger_distance_m", p.danger_distance_m);
    p.warning_distance_m = declare_parameter("warning_distance_m", p.warning_distance_m);
    p.hysteresis_m = declare_parameter("hysteresis_m", p.hysteresis_m);
    p.approach_min_decrease_m = declare_parameter("approach_min_decrease_m", p.approach_min_decrease_m);
    p.approach_max_decrease_m = declare_parameter("approach_max_decrease_m", p.approach_max_decrease_m);
    p.approach_consecutive = static_cast<int>(declare_parameter("approach_consecutive_scans", 2));
    p.history_size = static_cast<std::size_t>(declare_parameter("history_size", 10));
    scan_timeout_s_ = declare_parameter("scan_timeout_s", 3.5);
    p.max_scan_gap_s = scan_timeout_s_;
    // 경고 거리가 위험 거리보다 작거나 같은 등 말이 안 되는 설정이면 시작하지 않음
    if (p.warning_distance_m <= p.danger_distance_m || p.approach_consecutive < 1 || p.history_size < 1) {
      throw std::invalid_argument("invalid thresholds: need warning > danger, consecutive >= 1, history >= 1");
    }
    analyzer_ = std::make_unique<ObstacleAnalyzer>(p);

    style_.frame_id = declare_parameter("frame_id", std::string("radar_link"));
    style_.lifetime_s = declare_parameter("marker_lifetime_s", 3.0);
    style_.danger_m = p.danger_distance_m;
    style_.warning_m = p.warning_distance_m;
    style_.history_size = p.history_size;
    style_.show_rays = declare_parameter("show_diagnostic_rays", false);
    // Empty: derived from the "server" string in /radar/scan_info (radar_node source:=MOCK / REPLAY).
    source_label_param_ = declare_parameter("source_label", std::string(""));
    style_.source_label = source_label_param_;

    // CSV 폴더: 비어 있으면 ~/radar_ros2_data, "~/" 로 시작하면 홈 폴더로 바꿈
    const bool csv_enabled = declare_parameter("csv_enabled", true);
    std::string dir = declare_parameter("csv_output_dir", std::string(""));
    if (dir.empty()) {
      const char *home = std::getenv("HOME");
      dir = std::string(home ? home : ".") + "/radar_ros2_data";
    } else if (dir.rfind("~/", 0) == 0) {
      const char *home = std::getenv("HOME");
      dir = std::string(home ? home : ".") + dir.substr(1);
    }
    if (csv_enabled) {
      const std::string tag = make_run_tag();
      raw_csv_ = std::make_unique<AsyncCsvWriter>(create_unique_csv(dir, "radar_raw", tag), kRawHeader);
      summary_csv_ = std::make_unique<AsyncCsvWriter>(create_unique_csv(dir, "radar_summary", tag), kSummaryHeader);
      RCLCPP_INFO(get_logger(), "CSV logging to %s and %s", raw_csv_->path().c_str(), summary_csv_->path().c_str());
    }

    // 발행할 토픽들 (모두 Reliable: 경고는 놓치면 안 되므로)
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/radar/markers", rclcpp::QoS(10));
    risk_pub_ = create_publisher<std_msgs::msg::String>("/radar/risk_level", rclcpp::QoS(10));
    approach_pub_ = create_publisher<std_msgs::msg::String>("/radar/approach_status", rclcpp::QoS(10));
    min_pub_ = create_publisher<std_msgs::msg::Float32>("/radar/min_distance", rclcpp::QoS(10));
    alert_pub_ = create_publisher<DiagnosticArray>("/radar/obstacle_alert", rclcpp::QoS(10));

    // 구독할 토픽들. /scan 은 센서용 Best Effort, 연결 상태는 늦게 접속해도 마지막 값을 받는 transient_local
    scan_sub_ = create_subscription<LaserScan>("/scan", rclcpp::SensorDataQoS(),
                                               [this](LaserScan::ConstSharedPtr msg) { on_scan(*msg); });
    info_sub_ = create_subscription<DiagnosticArray>("/radar/scan_info", rclcpp::QoS(50).reliable(),
                                                     [this](DiagnosticArray::ConstSharedPtr msg) { on_info(*msg); });
    conn_sub_ = create_subscription<std_msgs::msg::String>(
        "/radar/connection_status", rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr msg) { on_connection(msg->data); });
    // 0.2초마다: 미뤄 둔 CSV 기록 처리 + 데이터 끊김(scan_timeout_s) 검사
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { on_timer(); });

    // 첫 데이터가 오기 전까지는 "데이터 없음" 화면을 보여 줌
    publish_expired("waiting for /scan");
    RCLCPP_INFO(get_logger(), "Thresholds: DANGER <= %.2f m, WARNING <= %.2f m, hysteresis %.2f m; approach: "
                "%d decreases >= %.2f m; history %zu scans; timeout %.1f s",
                p.danger_distance_m, p.warning_distance_m, p.hysteresis_m, p.approach_consecutive,
                p.approach_min_decrease_m, p.history_size, scan_timeout_s_);
  }

  // 종료할 때: 미뤄 둔 기록까지 모두 CSV에 씀
  ~ObstacleMonitor() override {
    flush_pending(true);
    if (raw_csv_) raw_csv_->flush();
    if (summary_csv_) summary_csv_->flush();
  }

private:
  // /scan 을 받을 때마다: 분석 -> 상태 변화 로그 -> 마커·경고 발행 -> CSV 기록(부가 정보와 짝지어서)
  void on_scan(const LaserScan &msg) {
    if (msg.header.frame_id != style_.frame_id) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "/scan frame '%s' != expected '%s'",
                           msg.header.frame_id.c_str(), style_.frame_id.c_str());
    }
    ScanInput scan;
    scan.stamp_s = rclcpp::Time(msg.header.stamp).seconds();
    scan.angle_min = msg.angle_min;
    scan.angle_increment = msg.angle_increment;
    scan.range_min = msg.range_min;
    scan.range_max = msg.range_max;
    scan.ranges = msg.ranges;
    style_.range_max_m = msg.range_max;
    if (!scan.ranges.empty()) {
      style_.fov_min_rad = msg.angle_min;
      style_.fov_max_rad = msg.angle_min + msg.angle_increment * static_cast<double>(scan.ranges.size() - 1);
      style_.sample_count = scan.ranges.size();
    }

    // ROS 메시지를 분석기 입력으로 옮긴 뒤 분석 실행
    const AnalysisResult result = analyzer_->update(scan);
    last_scan_time_ = now();
    expired_ = false;
    if (!result.reset_reason.empty()) {
      RCLCPP_INFO(get_logger(), "Analysis history reset (%s)", result.reset_reason.c_str());
    }
    log_transitions(result);

    // 보드의 radar_node는 /scan 과 /radar/scan_info 를 같은 시각으로 보내므로, 시각으로 둘을 짝지음
    const int64_t stamp_ns = to_ns(msg.header.stamp);
    StatusInfo status{connection_, ""};
    auto info_it = infos_.find(stamp_ns);
    if (info_it != infos_.end()) status.scan_id = info_it->second.get("scan_id");
    markers_pub_->publish(build_scan_markers(result, scan, analyzer_->history(), style_, status, msg.header.stamp));
    publish_alerts(result, status.scan_id, msg.header.stamp);

    // 부가 정보가 이미 와 있으면 바로 CSV에 쓰고, 아니면 잠시 보관 (최대 1초 기다림)
    PendingRecord rec{stamp_ns, now(), std::move(scan), result, connection_};
    if (info_it != infos_.end()) {
      write_records(rec, &info_it->second);
      infos_.erase(info_it);
    } else {
      pending_.push_back(std::move(rec));
    }
  }

  // /radar/scan_info 를 받으면: 기다리던 스캔이 있으면 짝지어 CSV에 쓰고, 없으면 보관 (최대 64개)
  void on_info(const DiagnosticArray &msg) {
    if (msg.status.empty()) return;
    ScanInfo info;
    for (const auto &kv : msg.status.front().values) info.values[kv.key] = kv.value;
    if (source_label_param_.empty()) {
      const std::string label = source_label_for(info.get("server"));
      if (label != style_.source_label) {
        // /scan of this stamp may already be drawn without the label: show it right away.
        style_.source_label = label;
        markers_pub_->publish(source_label_markers(style_, msg.header.stamp, expired_ ? 0.0 : style_.lifetime_s));
      }
    }
    const int64_t stamp_ns = to_ns(msg.header.stamp);
    for (auto it = pending_.begin(); it != pending_.end(); ++it) {
      if (it->stamp_ns == stamp_ns) {
        write_records(*it, &info);
        pending_.erase(it);
        return;
      }
    }
    infos_[stamp_ns] = std::move(info);
    while (infos_.size() > 64) infos_.erase(infos_.begin());
  }

  // 보드 radar_node의 연결 상태가 바뀌었을 때. CONNECTED 가 아니면 화면을 비우고 UNKNOWN으로
  void on_connection(const std::string &state) {
    if (state == connection_) return;
    RCLCPP_INFO(get_logger(), "Board link (radar_node <-> MCU): %s -> %s", connection_.c_str(), state.c_str());
    connection_ = state;
    if (state != "CONNECTED" && !expired_) {
      expire("connection " + state);
    } else if (expired_) {
      // Keep the NO DATA status in step with the link instead of showing a stale state.
      publish_expired(state == "CONNECTED" ? "connected, waiting for /scan" : "connection " + state);
    }
  }

  // 0.2초마다 실행: 1초 넘게 짝을 못 찾은 기록은 그냥 쓰고, 마지막 /scan 이 scan_timeout_s(기본 4.5초, 측량 모드 12초) 넘게 지났으면 만료 처리
  void on_timer() {
    flush_pending(false);
    if (!expired_ && last_scan_time_ && (now() - *last_scan_time_).seconds() > scan_timeout_s_) {
      expire("no /scan for " + fixed(scan_timeout_s_, 1) + " s");
    } else if (expired_ && (now() - last_expired_publish_).seconds() > 1.0) {
      // Re-send guides + NO DATA (without DELETEALL) so an RViz started later still shows them.
      markers_pub_->publish(build_expired_markers(style_, expired_reason_, connection_, now(), false));
      last_expired_publish_ = now();
    }
  }

  static std::string source_label_for(const std::string &server) {
    std::string upper = server;
    for (auto &c : upper) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    if (upper.find("REPLAY") != std::string::npos) return "RECORDED REPLAY";
    if (upper.find("MOCK") != std::string::npos) return "MOCK DATA";
    return "";
  }

  void expire(const std::string &reason) {
    if (expired_) return;
    expired_ = true;
    flush_pending(true);
    analyzer_->reset(reason);
    RCLCPP_WARN(get_logger(), "Data expired (%s): markers cleared, risk/approach UNKNOWN", reason.c_str());
    publish_expired(reason);
    AnalysisResult unknown;
    publish_alerts(unknown, "", now());
    if (summary_csv_) {
      const int64_t ns = now().nanoseconds();
      summary_csv_->write_row({"", iso_utc(ns), std::to_string(ns), "", "", "", "", "", "", "", "UNKNOWN", "UNKNOWN",
                               "UNKNOWN", "", "", "", "0", connection_, "data_expired: " + reason});
    }
  }

  // 데이터 없음 화면 발행
  void publish_expired(const std::string &reason) {
    expired_reason_ = reason;
    last_expired_publish_ = now();
    markers_pub_->publish(build_expired_markers(style_, reason, connection_, last_expired_publish_));
  }

  // 위험도·접근 상태가 "바뀔 때만" 로그를 남김 (매 스캔마다 남기면 로그가 너무 많아짐)
  void log_transitions(const AnalysisResult &r) {
    if (r.risk != last_risk_) {
      RCLCPP_INFO(get_logger(), "Risk %s -> %s (min %s m)", to_string(last_risk_), to_string(r.risk),
                  r.min_distance_m ? fixed(*r.min_distance_m, 3).c_str() : "n/a");
      last_risk_ = r.risk;
    }
    if (r.approach != last_approach_) {
      if (r.approach == ApproachStatus::kApproaching && r.approach_evidence) {
        RCLCPP_WARN(get_logger(), "APPROACHING at %+.0f deg: %.2f m -> %.2f m over %d scans",
                    r.approach_evidence->angle_rad * kRadToDeg, r.approach_evidence->start_m,
                    r.approach_evidence->latest_m, r.approach_evidence->consecutive);
      } else {
        RCLCPP_INFO(get_logger(), "Approach %s -> %s", to_string(last_approach_), to_string(r.approach));
      }
      last_approach_ = r.approach;
    }
  }

  // 경고 토픽 4종 발행: 위험도 글자, 접근 상태 글자, 최소 거리 숫자, 그리고 모든 정보를 담은 진단 메시지
  void publish_alerts(const AnalysisResult &r, const std::string &scan_id, const builtin_interfaces::msg::Time &stamp) {
    std_msgs::msg::String s;
    s.data = to_string(r.risk);
    risk_pub_->publish(s);
    s.data = to_string(r.approach);
    approach_pub_->publish(s);
    std_msgs::msg::Float32 d;
    d.data = r.min_distance_m ? static_cast<float>(*r.min_distance_m) : std::numeric_limits<float>::quiet_NaN();
    min_pub_->publish(d);

    DiagnosticArray arr;
    arr.header.stamp = stamp;
    arr.header.frame_id = style_.frame_id;
    DiagnosticStatus st;
    st.name = "radar/obstacle";
    st.hardware_id = "uno-q-hc-sr04";
    // 진단 단계: UNKNOWN -> STALE, DANGER -> ERROR, WARNING 또는 접근 중 -> WARN, 그 외 -> OK
    if (r.risk == RiskLevel::kUnknown) {
      st.level = DiagnosticStatus::STALE;
    } else if (r.risk == RiskLevel::kDanger) {
      st.level = DiagnosticStatus::ERROR;
    } else if (r.risk == RiskLevel::kWarning || r.approach == ApproachStatus::kApproaching) {
      st.level = DiagnosticStatus::WARN;
    } else {
      st.level = DiagnosticStatus::OK;
    }
    st.message = std::string(to_string(r.risk)) + " / " + to_string(r.approach);
    auto kv = [&st](const std::string &k, const std::string &v) {
      KeyValue x;
      x.key = k;
      x.value = v;
      st.values.push_back(x);
    };
    kv("scan_id", scan_id);
    kv("risk_level", to_string(r.risk));
    kv("minimum_distance_m", r.min_distance_m ? fixed(*r.min_distance_m, 3) : "");
    kv("minimum_angle_deg", r.min_angle_rad ? fixed(*r.min_angle_rad * kRadToDeg, 1) : "");
    kv("approach_status", to_string(r.approach));
    kv("approach_angle_deg", r.approach_evidence ? fixed(r.approach_evidence->angle_rad * kRadToDeg, 1) : "");
    kv("approach_change_m", r.approach_evidence ? fixed(r.approach_evidence->change_m, 3) : "");
    kv("valid_count", std::to_string(r.valid_count));
    kv("sample_count", std::to_string(r.sample_count));
    kv("history_scans", std::to_string(r.history_scans));
    kv("connection_status", connection_);
    arr.status.push_back(st);
    alert_pub_->publish(arr);
  }

  // 미뤄 둔 기록 처리. all=true 면 전부, 아니면 1초 넘게 기다린 것만
  void flush_pending(bool all) {
    const rclcpp::Time t = now();
    while (!pending_.empty() && (all || (t - pending_.front().received).seconds() > 1.0)) {
      write_records(pending_.front(), nullptr);  // 부가 정보가 끝내 안 옴: 거리값만으로 알 수 있는 만큼 기록
      pending_.erase(pending_.begin());
    }
  }

  // CSV 기록: 원본 파일에는 칸마다 1줄(15도 모드 11줄, 측량 모드 51줄), 요약 파일에는 스캔당 1줄
  void write_records(const PendingRecord &rec, const ScanInfo *info) {
    if (!raw_csv_ || !summary_csv_) return;
    const auto &r = rec.result;
    const std::string scan_id = info ? info->get("scan_id") : "";
    const std::string session = info ? info->get("session_id") : "";
    const std::string ts = iso_utc(rec.stamp_ns);
    const std::string ns = std::to_string(rec.stamp_ns);
    const std::string min_d = r.min_distance_m ? fixed(*r.min_distance_m, 3) : "";  // 무효면 0이 아니라 빈 칸
    const auto reasons = info ? split(info->get("failure_reasons"), ',') : std::vector<std::string>{};
    const auto echo = info ? split(info->get("echo_us"), ',') : std::vector<std::string>{};
    for (std::size_t i = 0; i < rec.scan.ranges.size(); ++i) {
      const float range = rec.scan.ranges[i];
      const bool valid = is_valid_range(range, rec.scan.range_min, rec.scan.range_max);
      const double angle = (rec.scan.angle_min + static_cast<double>(i) * rec.scan.angle_increment) * kRadToDeg;
      std::string reason = i < reasons.size() ? reasons[i] : derived_failure(range, rec.scan.range_min, rec.scan.range_max);
      if (valid) reason.clear();
      raw_csv_->write_row({scan_id, ts, ns, session, std::to_string(i), fixed(angle, 1),
                           valid ? std::to_string(static_cast<int>(std::lround(range * 1000.0))) : "",
                           valid ? "1" : "0", reason, i < echo.size() ? echo[i] : "", min_d, to_string(r.risk),
                           to_string(r.approach), rec.connection});
    }
    const auto &ev = r.approach_evidence;
    summary_csv_->write_row({scan_id, ts, ns, session, info ? info->get("mcu_scan_id") : "",
                             info ? info->get("complete") : "", std::to_string(r.sample_count),
                             std::to_string(r.valid_count), min_d,
                             r.min_angle_rad ? fixed(*r.min_angle_rad * kRadToDeg, 1) : "", to_string(r.risk),
                             to_string(r.raw_risk), to_string(r.approach),
                             ev ? fixed(ev->angle_rad * kRadToDeg, 1) : "", ev ? fixed(ev->change_m, 3) : "",
                             ev ? std::to_string(ev->consecutive) : "", std::to_string(r.history_scans),
                             rec.connection,
                             r.reset_reason.empty() ? (info ? "" : "metadata_missing") : "reset: " + r.reset_reason});
  }

  // --- 노드가 기억하는 상태 ---
  std::unique_ptr<ObstacleAnalyzer> analyzer_;
  MarkerStyle style_;
  std::string source_label_param_;
  std::string expired_reason_;
  rclcpp::Time last_expired_publish_{0, 0, RCL_ROS_TIME};
  double scan_timeout_s_ = 3.5;
  std::unique_ptr<AsyncCsvWriter> raw_csv_;
  std::unique_ptr<AsyncCsvWriter> summary_csv_;
  std::string connection_ = "UNKNOWN";
  std::optional<rclcpp::Time> last_scan_time_;
  bool expired_ = true;  // 지금 "데이터 없음" 상태인지 (시작할 때는 데이터가 없으므로 true)
  RiskLevel last_risk_ = RiskLevel::kUnknown;
  ApproachStatus last_approach_ = ApproachStatus::kUnknown;
  std::map<int64_t, ScanInfo> infos_;    // 짝이 될 /scan 을 기다리는 부가 정보 (시각 -> 정보)
  std::vector<PendingRecord> pending_;   // 짝이 될 부가 정보를 기다리는 스캔

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr risk_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr approach_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr min_pub_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr alert_pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr info_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr conn_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace radar_ros2_pc

// 프로그램 시작점: ROS 2를 켜고 노드를 실행. 설정 오류 등으로 실패하면 이유를 출력하고 종료 코드 1
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<radar_ros2_pc::ObstacleMonitor>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("obstacle_monitor"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
