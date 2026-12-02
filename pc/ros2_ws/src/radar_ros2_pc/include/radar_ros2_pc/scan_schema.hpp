// Validation and conversion of radar-ros2 WebSocket messages (schema "radar-ros2.scan" v1,
// docs/PROTOCOL.md). ROS-independent C++ port of the original Python ScanValidator; its behaviour
// is pinned by a golden master recorded from the Python code (test/fixtures/schema_golden_python_v1.json).
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <boost/json/value.hpp>

namespace radar_ros2_pc {

constexpr const char *kSchemaName = "radar-ros2.scan";
constexpr int kSchemaVersion = 1;

// A message that must not be published. reason() is the short machine key reported in
// /diagnostics ("sample_count", "duplicate_scan_id", ...), identical to the Python keys.
class ScanRejected : public std::runtime_error {
public:
  ScanRejected(std::string reason, std::string detail);
  const std::string &reason() const { return reason_; }
  const std::string &detail() const { return detail_; }

private:
  std::string reason_;
  std::string detail_;
};

struct ValidatorConfig {
  int expected_count = 11;
  double expected_start_deg = -75.0;  // index 0
  double expected_step_deg = 15.0;
  double angle_tolerance_deg = 0.5;
  double range_min_m = 0.02;
  double range_max_m = 2.0;
  std::size_t max_sessions = 16;  // sessions remembered for duplicate detection (bounded memory)
};

// A validated scan, re-ordered by sample_index. Raw JSON values are kept where the original
// receiver forwarded them verbatim (scan_info), so formatting stays identical.
struct ValidatedScan {
  int64_t scan_id = 0;
  std::string session_id;
  boost::json::value mcu_scan_id;
  bool complete = false;
  bool was_ordered = true;
  double angle_min_rad = 0.0;
  double angle_increment_rad = 0.0;
  double angle_max_rad = 0.0;
  std::vector<double> ranges;                     // metres; invalid: +inf / -inf / NaN (REP 117)
  std::vector<std::string> failure_reasons;       // "" for a valid slot
  std::vector<std::optional<int64_t>> distances_mm;  // empty for an invalid slot (never 0)
  std::vector<boost::json::value> echo_us;
  int valid_count = 0;
  double time_increment_s = 0.0;
  double scan_time_s = 0.0;
  boost::json::value linux_time;
  boost::json::value sweep_ms;
  boost::json::value period_ms;
};

// Stateful validator: remembers the last accepted scan_id per session (duplicate / stale detection).
class ScanValidator {
public:
  explicit ScanValidator(ValidatorConfig config = {});

  // Returns the normalized scan or throws ScanRejected. Rules: docs/PROTOCOL.md §3.
  ValidatedScan validate(const boost::json::value &message);
  void reset() { last_ids_.clear(); }
  const ValidatorConfig &config() const { return config_; }

private:
  ValidatorConfig config_;
  std::vector<std::pair<std::string, int64_t>> last_ids_;  // oldest first
};

enum class MessageType { kScan, kHello, kHeartbeat, kOther };

// Parses one WebSocket text frame. Returns nullopt (and the parser error) for malformed JSON.
std::optional<boost::json::value> parse_json_text(std::string_view text, std::string *error = nullptr);
MessageType message_type(const boost::json::value &message);

// Compatibility check of the board's hello against the expected geometry. Mismatches do not
// disconnect (scans would be rejected anyway); they are logged and shown in /diagnostics.
struct HelloInfo {
  std::string server;
  std::string session_id;
  std::string summary;                // "11 samples from -75 deg step 15 deg"
  std::vector<std::string> problems;  // empty when compatible
};
HelloInfo check_hello(const boost::json::value &hello, const ValidatorConfig &config);

// /radar/scan_info key/value pairs, in the order and format of the original receiver.
std::vector<std::pair<std::string, std::string>> scan_info_values(const ValidatedScan &scan);

// Python str() of a JSON value as json.loads would produce it (null -> "None", true -> "True",
// floats in repr form). Used where the original receiver formatted values with str().
std::string python_str(const boost::json::value &value);
std::string python_float_repr(double value);
// The original _kv() helper: like python_str but null -> "".
std::string kv_str(const boost::json::value &value);

}  // namespace radar_ros2_pc
