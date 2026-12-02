#include "radar_ros2_pc/scan_schema.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

#include <boost/json.hpp>

namespace radar_ros2_pc {
namespace {
namespace json = boost::json;

constexpr double kDegToRad = M_PI / 180.0;  // same constant as Python's math.radians
constexpr const char *kRequiredScanFields[] = {"scan_id", "session_id", "sample_count", "geometry", "samples"};
constexpr const char *kRequiredSampleFields[] = {"sample_index", "angle_deg", "distance_mm", "valid",
                                                 "failure_reason"};

// Numbers only: JSON booleans and strings are never coerced (the board always sends integers).
std::optional<double> as_number(const json::value *v) {
  if (!v) return std::nullopt;
  if (const auto *p = v->if_int64()) return static_cast<double>(*p);
  if (const auto *p = v->if_uint64()) return static_cast<double>(*p);
  if (const auto *p = v->if_double()) return *p;
  return std::nullopt;
}

// JSON integers only (Python: isinstance(x, int)); 4.0 is not an index.
std::optional<int64_t> as_integer(const json::value *v) {
  if (!v) return std::nullopt;
  if (const auto *p = v->if_int64()) return *p;
  if (const auto *p = v->if_uint64()) {
    if (*p <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) return static_cast<int64_t>(*p);
  }
  return std::nullopt;
}

// geometry.count: an integer, or a float with an integral value.
std::optional<int64_t> as_count(const json::value *v) {
  if (auto i = as_integer(v)) return i;
  if (v && v->is_double() && std::isfinite(v->get_double()) && v->get_double() == std::floor(v->get_double())) {
    return static_cast<int64_t>(v->get_double());
  }
  return std::nullopt;
}

bool number_equals(const json::value *v, int64_t expected) {
  if (auto i = as_integer(v)) return *i == expected;
  if (v && v->is_double()) return v->get_double() == static_cast<double>(expected);
  return false;
}

// Python truthiness of a JSON value.
bool truthy(const json::value &v) {
  switch (v.kind()) {
    case json::kind::null: return false;
    case json::kind::bool_: return v.get_bool();
    case json::kind::int64: return v.get_int64() != 0;
    case json::kind::uint64: return v.get_uint64() != 0;
    case json::kind::double_: return v.get_double() != 0.0;
    case json::kind::string: return !v.get_string().empty();
    case json::kind::array: return !v.get_array().empty();
    case json::kind::object: return !v.get_object().empty();
  }
  return false;
}

bool is_string(const json::value *v, std::string_view expected) {
  return v && v->is_string() && std::string_view(v->get_string()) == expected;
}

// Short repr for rejection details (logged only, not part of any contract).
std::string repr(const json::value *v) {
  if (!v) return "None";
  if (v->is_string()) return "'" + std::string(v->get_string()) + "'";
  std::string s = python_str(*v);
  if (s.size() > 80) s = s.substr(0, 77) + "...";
  return s;
}

std::string fmt_number(double v) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%g", v);
  return buf;
}

std::string join(const std::vector<std::string> &items) {
  std::string out;
  for (std::size_t i = 0; i < items.size(); ++i) {
    if (i) out += ',';
    out += items[i];
  }
  return out;
}

double encode_invalid(const std::string &reason) {
  // REP 117: +inf nothing reflected within range, -inf closer than range_min, NaN no usable measurement.
  if (reason == "echo_timeout" || reason == "too_far") return std::numeric_limits<double>::infinity();
  if (reason == "too_near") return -std::numeric_limits<double>::infinity();
  return std::numeric_limits<double>::quiet_NaN();
}
}  // namespace

ScanRejected::ScanRejected(std::string reason, std::string detail)
    : std::runtime_error(reason + ": " + detail), reason_(std::move(reason)), detail_(std::move(detail)) {}

ScanValidator::ScanValidator(ValidatorConfig config) : config_(config) {}

ValidatedScan ScanValidator::validate(const json::value &message) {
  const json::object *msg = message.if_object();
  if (!msg || !is_string(msg->if_contains("type"), "scan")) {
    throw ScanRejected("not_a_scan", "message type is not 'scan'");
  }
  const json::value *version = msg->if_contains("schema_version");
  if (!number_equals(version, kSchemaVersion)) {
    throw ScanRejected("schema_version", "got " + repr(version) + ", expected " + std::to_string(kSchemaVersion));
  }
  for (const char *key : kRequiredScanFields) {
    if (!msg->contains(key)) throw ScanRejected("missing_field", key);
  }

  const json::object *geometry = msg->at("geometry").if_object();
  if (!geometry) throw ScanRejected("bad_geometry", "geometry is not an object");
  const auto start = as_number(geometry->if_contains("start_deg"));
  const auto step = as_number(geometry->if_contains("step_deg"));
  const auto count = as_count(geometry->if_contains("count"));
  if (!start || !step || !count) {
    throw ScanRejected("bad_geometry", "start_deg, step_deg and count must be numbers");
  }
  const json::array *samples = msg->at("samples").if_array();
  if (!samples) throw ScanRejected("bad_samples", "samples is not a list");
  const int64_t expected = config_.expected_count;
  if (*count != expected || !number_equals(&msg->at("sample_count"), expected) ||
      static_cast<int64_t>(samples->size()) != expected) {
    throw ScanRejected("sample_count", "geometry.count=" + std::to_string(*count) + " sample_count=" +
                                           repr(&msg->at("sample_count")) + " len(samples)=" +
                                           std::to_string(samples->size()) + ", expected " + std::to_string(expected));
  }
  if (*step <= 0) throw ScanRejected("bad_geometry", "step_deg=" + fmt_number(*step));
  // Index i must be (expected_start + i * expected_step): checked at both ends of the (linear) fan.
  const double tol = config_.angle_tolerance_deg;
  for (int64_t i : {int64_t{0}, *count - 1}) {
    const double got = *start + static_cast<double>(i) * *step;
    const double want = config_.expected_start_deg + static_cast<double>(i) * config_.expected_step_deg;
    if (std::fabs(got - want) > tol) {
      throw ScanRejected("geometry_mismatch", "start_deg=" + fmt_number(*start) + " step_deg=" + fmt_number(*step) +
                                                  ", expected " + fmt_number(config_.expected_start_deg) + " / " +
                                                  fmt_number(config_.expected_step_deg));
    }
  }

  std::vector<const json::object *> by_index(static_cast<std::size_t>(*count), nullptr);
  bool was_ordered = true;
  int64_t position = 0;
  for (const json::value &item : *samples) {
    const json::object *s = item.if_object();
    bool complete_fields = s != nullptr;
    for (const char *key : kRequiredSampleFields) complete_fields = complete_fields && s->contains(key);
    if (!complete_fields) throw ScanRejected("bad_sample", "sample missing fields: " + repr(&item));
    const auto idx = as_integer(s->if_contains("sample_index"));
    if (!idx || *idx < 0 || *idx >= *count) {
      throw ScanRejected("bad_index", "sample_index=" + repr(s->if_contains("sample_index")));
    }
    if (by_index[static_cast<std::size_t>(*idx)]) {
      throw ScanRejected("duplicate_index", "sample_index " + std::to_string(*idx) + " appears twice");
    }
    const auto angle = as_number(s->if_contains("angle_deg"));
    if (!angle) throw ScanRejected("bad_sample", "sample " + std::to_string(*idx) + ": angle_deg is not a number");
    const double expected_angle = *start + static_cast<double>(*idx) * *step;
    if (std::fabs(*angle - expected_angle) > tol) {
      throw ScanRejected("angle_mismatch", "sample " + std::to_string(*idx) + ": angle " + fmt_number(*angle) +
                                               " deg, expected " + fmt_number(expected_angle) + " deg");
    }
    by_index[static_cast<std::size_t>(*idx)] = s;
    was_ordered = was_ordered && *idx == position++;
  }

  const std::string session = python_str(msg->at("session_id"));
  const auto scan_id = as_integer(&msg->at("scan_id"));
  if (!scan_id) throw ScanRejected("bad_scan_id", "scan_id=" + repr(&msg->at("scan_id")));
  auto last = std::find_if(last_ids_.begin(), last_ids_.end(), [&](const auto &e) { return e.first == session; });
  if (last != last_ids_.end() && *scan_id <= last->second) {
    throw ScanRejected("duplicate_scan_id", "scan_id " + std::to_string(*scan_id) + " <= last accepted " +
                                                std::to_string(last->second) + " (session " + session + ")");
  }

  ValidatedScan out;
  out.scan_id = *scan_id;
  out.session_id = session;
  for (const json::object *s : by_index) {
    const json::value &reason_value = s->at("failure_reason");
    std::string reason;
    if (truthy(reason_value)) {
      reason = reason_value.is_string() ? std::string(reason_value.get_string()) : python_str(reason_value);
    }
    const auto distance = as_number(s->if_contains("distance_mm"));
    bool valid = truthy(s->at("valid")) && distance.has_value();
    double range = 0.0;
    if (valid) {
      range = *distance / 1000.0;
      if (!(config_.range_min_m <= range && range <= config_.range_max_m)) {
        valid = false;
        reason = range < config_.range_min_m ? "too_near" : "too_far";
      }
    }
    if (valid) {
      out.ranges.push_back(range);
      out.failure_reasons.emplace_back();
      out.distances_mm.push_back(static_cast<int64_t>(std::nearbyint(*distance)));  // round half to even
    } else {
      if (reason.empty()) reason = "invalid";
      out.ranges.push_back(encode_invalid(reason));
      out.failure_reasons.push_back(reason);
      out.distances_mm.push_back(std::nullopt);
    }
    const json::value *echo = s->if_contains("echo_us");
    out.echo_us.push_back(echo ? *echo : json::value(nullptr));
  }

  // time_increment: median spacing of consecutive integer offsets (upper median, as in Python).
  std::vector<int64_t> steps;
  for (std::size_t i = 1; i < by_index.size(); ++i) {
    const auto a = as_integer(by_index[i - 1]->if_contains("offset_ms"));
    const auto b = as_integer(by_index[i]->if_contains("offset_ms"));
    if (a && b) steps.push_back(*b - *a);
  }
  if (!steps.empty()) {
    std::sort(steps.begin(), steps.end());
    out.time_increment_s = std::max(0.0, static_cast<double>(steps[steps.size() / 2]) / 1000.0);
  }
  const json::value *period = msg->if_contains("period_ms");
  const auto period_value = as_number(period);
  out.scan_time_s = period_value && *period_value > 0 ? *period_value / 1000.0 : 0.0;

  const json::value *complete = msg->if_contains("complete");
  out.complete = complete && truthy(*complete);
  out.was_ordered = was_ordered;
  out.angle_min_rad = *start * kDegToRad;
  out.angle_increment_rad = *step * kDegToRad;
  out.angle_max_rad = (*start + static_cast<double>(*count - 1) * *step) * kDegToRad;
  out.valid_count = static_cast<int>(std::count(out.failure_reasons.begin(), out.failure_reasons.end(), ""));
  auto raw = [msg](const char *key) {
    const json::value *v = msg->if_contains(key);
    return v ? *v : json::value(nullptr);
  };
  out.mcu_scan_id = raw("mcu_scan_id");
  out.linux_time = raw("linux_time");
  out.sweep_ms = raw("sweep_ms");
  out.period_ms = raw("period_ms");

  if (last != last_ids_.end()) {
    last_ids_.erase(last);
  } else if (last_ids_.size() >= config_.max_sessions && !last_ids_.empty()) {
    last_ids_.erase(last_ids_.begin());
  }
  last_ids_.emplace_back(session, *scan_id);
  return out;
}

std::optional<json::value> parse_json_text(std::string_view text, std::string *error) {
  boost::system::error_code ec;
  json::parse_options options;
  options.max_depth = 32;  // bounded nesting; the frame size is already bounded by the WebSocket client
  json::value v = json::parse(text, ec, json::storage_ptr(), options);
  if (ec) {
    if (error) *error = ec.message();
    return std::nullopt;
  }
  return v;
}

MessageType message_type(const json::value &message) {
  const json::object *obj = message.if_object();
  if (!obj) return MessageType::kOther;
  const json::value *type = obj->if_contains("type");
  if (is_string(type, "scan")) return MessageType::kScan;
  if (is_string(type, "hello")) return MessageType::kHello;
  if (is_string(type, "heartbeat")) return MessageType::kHeartbeat;
  return MessageType::kOther;
}

HelloInfo check_hello(const json::value &hello, const ValidatorConfig &config) {
  HelloInfo info;
  const json::object *h = hello.if_object();
  if (!h) {
    info.problems.push_back("hello is not a JSON object");
    return info;
  }
  auto field = [](const json::object *o, const char *key) {
    const json::value *v = o ? o->if_contains(key) : nullptr;
    return v ? python_str(*v) : std::string("None");
  };
  info.server = field(h, "server");
  info.session_id = field(h, "session_id");
  const json::value *gv = h->if_contains("geometry");
  const json::object *g = gv ? gv->if_object() : nullptr;
  info.summary = field(g, "count") + " samples from " + field(g, "start_deg") + " deg step " + field(g, "step_deg") +
                 " deg";
  const json::value *version = h->if_contains("schema_version");
  if (version && !number_equals(version, kSchemaVersion)) {
    info.problems.push_back("board schema_version " + repr(version) + " but this receiver expects " +
                            std::to_string(kSchemaVersion) + "; scans will be rejected");
  }
  const json::value *count = g ? g->if_contains("count") : nullptr;
  if (count && !count->is_null() && !number_equals(count, config.expected_count)) {
    info.problems.push_back("Board sends " + repr(count) + " samples per scan but expected_sample_count=" +
                            std::to_string(config.expected_count) + "; scans will be rejected");
  }
  const auto start = as_number(g ? g->if_contains("start_deg") : nullptr);
  if (start && std::fabs(*start - config.expected_start_deg) > config.angle_tolerance_deg) {
    info.problems.push_back("Board start_deg " + fmt_number(*start) + " but expected_start_deg=" +
                            fmt_number(config.expected_start_deg) + "; scans will be rejected");
  }
  const auto step = as_number(g ? g->if_contains("step_deg") : nullptr);
  if (step && std::fabs(*step - config.expected_step_deg) > config.angle_tolerance_deg) {
    info.problems.push_back("Board step_deg " + fmt_number(*step) + " but expected_step_deg=" +
                            fmt_number(config.expected_step_deg) + "; scans will be rejected");
  }
  return info;
}

std::vector<std::pair<std::string, std::string>> scan_info_values(const ValidatedScan &scan) {
  std::vector<std::string> distances, echo;
  for (const auto &d : scan.distances_mm) distances.push_back(d ? std::to_string(*d) : "");
  for (const auto &e : scan.echo_us) echo.push_back(kv_str(e));
  return {
      {"scan_id", std::to_string(scan.scan_id)},
      {"session_id", scan.session_id},
      {"mcu_scan_id", kv_str(scan.mcu_scan_id)},
      {"complete", scan.complete ? "1" : "0"},
      {"valid_count", std::to_string(scan.valid_count)},
      {"sample_count", std::to_string(scan.ranges.size())},
      {"failure_reasons", join(scan.failure_reasons)},
      {"distance_mm", join(distances)},
      {"echo_us", join(echo)},
      {"linux_time", kv_str(scan.linux_time)},
      {"sweep_ms", kv_str(scan.sweep_ms)},
      {"period_ms", kv_str(scan.period_ms)},
  };
}

std::string python_float_repr(double value) {
  if (std::isnan(value)) return "nan";
  if (std::isinf(value)) return value > 0 ? "inf" : "-inf";
  if (value == 0.0) return std::signbit(value) ? "-0.0" : "0.0";
  char buf[64];
  const auto res = std::to_chars(buf, buf + sizeof(buf), value, std::chars_format::scientific);  // shortest
  std::string s(buf, res.ptr);
  const bool negative = s[0] == '-';
  if (negative) s.erase(0, 1);
  const auto e = s.find('e');
  std::string digits = s.substr(0, e);
  digits.erase(std::remove(digits.begin(), digits.end(), '.'), digits.end());
  const int exponent = std::atoi(s.c_str() + e + 1);
  const int decpt = exponent + 1;  // value = 0.<digits> * 10^decpt
  const int n = static_cast<int>(digits.size());
  std::string out;
  if (decpt <= -4 || decpt > 16) {  // CPython float_repr_style 'short' switches to exponent form here
    out = digits.substr(0, 1);
    if (n > 1) out += "." + digits.substr(1);
    char exp_buf[16];
    std::snprintf(exp_buf, sizeof(exp_buf), "e%c%02d", exponent < 0 ? '-' : '+', std::abs(exponent));
    out += exp_buf;
  } else if (decpt <= 0) {
    out = "0." + std::string(static_cast<std::size_t>(-decpt), '0') + digits;
  } else if (decpt < n) {
    out = digits.substr(0, static_cast<std::size_t>(decpt)) + "." + digits.substr(static_cast<std::size_t>(decpt));
  } else {
    out = digits + std::string(static_cast<std::size_t>(decpt - n), '0') + ".0";
  }
  return negative ? "-" + out : out;
}

std::string python_str(const json::value &value) {
  switch (value.kind()) {
    case json::kind::null: return "None";
    case json::kind::bool_: return value.get_bool() ? "True" : "False";
    case json::kind::int64: return std::to_string(value.get_int64());
    case json::kind::uint64: return std::to_string(value.get_uint64());
    case json::kind::double_: return python_float_repr(value.get_double());
    case json::kind::string: return std::string(value.get_string());
    default: return json::serialize(value);
  }
}

std::string kv_str(const json::value &value) { return value.is_null() ? std::string() : python_str(value); }

}  // namespace radar_ros2_pc
