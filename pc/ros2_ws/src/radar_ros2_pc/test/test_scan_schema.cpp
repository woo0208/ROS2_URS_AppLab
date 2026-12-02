// C++ schema v1 validator: golden-master equivalence with the original Python ScanValidator
// (65 cases / 150 messages incl. 55 real powered-hardware scans), plus targeted receiver tests
// (geometry, mm->m, REP 117 encoding, duplicates, ordering, incomplete scans, malformed JSON,
// schema version, hello validation, formatting).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include <boost/json.hpp>

#include "radar_ros2_pc/scan_schema.hpp"

using namespace radar_ros2_pc;
namespace json = boost::json;

namespace {
constexpr double kDeg = M_PI / 180.0;

json::value load(const std::string &name) {
  std::ifstream f(std::string(RADAR_FIXTURES) + "/" + name);
  EXPECT_TRUE(f.good()) << name;
  std::stringstream ss;
  ss << f.rdbuf();
  return json::parse(ss.str());
}

json::value board_scan() { return load("board_assembler_scan.json"); }

json::object &sample(json::value &msg, std::size_t i) { return msg.at("samples").as_array().at(i).as_object(); }

std::string rejection(ScanValidator &v, const json::value &msg) {
  try {
    v.validate(msg);
  } catch (const ScanRejected &e) {
    return e.reason();
  }
  return "accepted";
}

std::string rejection(const json::value &msg) {
  ScanValidator v;
  return rejection(v, msg);
}

double decode(const json::value &v) {
  if (v.is_string()) {
    const std::string s(v.as_string());
    if (s == "inf") return std::numeric_limits<double>::infinity();
    if (s == "-inf") return -std::numeric_limits<double>::infinity();
    return std::numeric_limits<double>::quiet_NaN();
  }
  return v.to_number<double>();
}

void expect_same_double(double expected, double actual, const std::string &what) {
  if (std::isnan(expected)) {
    EXPECT_TRUE(std::isnan(actual)) << what;
  } else {
    EXPECT_EQ(expected, actual) << what;  // bit-exact: same IEEE arithmetic as Python
  }
}
}  // namespace

// ---- Golden master: identical decisions and values to the original Python validator ----------
TEST(SchemaGolden, MatchesOriginalPythonValidator) {
  const json::value golden = load("schema_golden_python_v1.json");
  std::size_t messages = 0, accepted = 0, rejected = 0;
  for (const auto &c : golden.at("cases").as_array()) {
    const std::string name(c.at("name").as_string());
    const auto &msgs = c.at("messages").as_array();
    const auto &expected = c.at("expected").as_array();
    ASSERT_EQ(msgs.size(), expected.size()) << name;
    ScanValidator v;  // one validator per case: duplicate detection is part of the sequence
    for (std::size_t i = 0; i < msgs.size(); ++i) {
      SCOPED_TRACE(name + " #" + std::to_string(i));
      ++messages;
      const auto &e = expected[i].as_object();
      if (e.contains("rejected")) {
        EXPECT_EQ(rejection(v, msgs[i]), std::string(e.at("rejected").as_string()));
        ++rejected;
        continue;
      }
      ValidatedScan s;
      try {
        s = v.validate(msgs[i]);
      } catch (const ScanRejected &err) {
        ADD_FAILURE() << "rejected (" << err.reason() << ": " << err.detail() << "), expected acceptance";
        continue;
      }
      ++accepted;
      EXPECT_EQ(s.scan_id, e.at("scan_id").as_int64());
      EXPECT_EQ(s.session_id, std::string(e.at("session_id").as_string()));
      EXPECT_EQ(s.complete, e.at("complete").as_bool());
      EXPECT_EQ(s.was_ordered, e.at("was_ordered").as_bool());
      expect_same_double(e.at("angle_min_rad").as_double(), s.angle_min_rad, "angle_min");
      expect_same_double(e.at("angle_increment_rad").as_double(), s.angle_increment_rad, "angle_increment");
      expect_same_double(e.at("angle_max_rad").as_double(), s.angle_max_rad, "angle_max");
      expect_same_double(e.at("time_increment_s").to_number<double>(), s.time_increment_s, "time_increment");
      expect_same_double(e.at("scan_time_s").to_number<double>(), s.scan_time_s, "scan_time");
      EXPECT_EQ(s.valid_count, e.at("valid_count").as_int64());
      const auto &ranges = e.at("ranges").as_array();
      ASSERT_EQ(s.ranges.size(), ranges.size());
      for (std::size_t k = 0; k < ranges.size(); ++k) {
        expect_same_double(decode(ranges[k]), s.ranges[k], "range " + std::to_string(k));
        EXPECT_EQ(s.failure_reasons[k], std::string(e.at("failure_reasons").as_array()[k].as_string()));
        const auto &d = e.at("distances_mm").as_array()[k];
        if (d.is_null()) {
          EXPECT_FALSE(s.distances_mm[k].has_value()) << "slot " << k;
        } else {
          ASSERT_TRUE(s.distances_mm[k].has_value()) << "slot " << k;
          EXPECT_EQ(*s.distances_mm[k], d.as_int64());
        }
      }
      const auto info = scan_info_values(s);
      const auto &want_info = e.at("scan_info").as_array();
      ASSERT_EQ(info.size(), want_info.size());
      for (std::size_t k = 0; k < info.size(); ++k) {
        EXPECT_EQ(info[k].first, std::string(want_info[k].as_array()[0].as_string()));
        EXPECT_EQ(info[k].second, std::string(want_info[k].as_array()[1].as_string())) << info[k].first;
      }
    }
  }
  EXPECT_EQ(messages, 150u);
  EXPECT_GT(accepted, 100u);
  EXPECT_GT(rejected, 20u);
}

// ---- 3/4/5. Geometry, index order and mm -> m -------------------------------------------------
TEST(Schema, GeometryIndexOrderAndMetres) {
  const auto s = ScanValidator().validate(board_scan());
  ASSERT_EQ(s.ranges.size(), 11u);
  EXPECT_DOUBLE_EQ(s.angle_min_rad, -75 * kDeg);
  EXPECT_DOUBLE_EQ(s.angle_increment_rad, 15 * kDeg);
  EXPECT_DOUBLE_EQ(s.angle_max_rad, 75 * kDeg);
  EXPECT_NEAR(s.angle_min_rad + 5 * s.angle_increment_rad, 0.0, 1e-12);       // index 5 straight ahead
  EXPECT_NEAR(s.angle_min_rad + 10 * s.angle_increment_rad, s.angle_max_rad, 1e-12);
  const auto msg = board_scan();
  for (std::size_t i = 0; i < 11; ++i) {
    const auto &d = msg.at("samples").as_array()[i].at("distance_mm");
    if (d.is_null()) continue;
    EXPECT_EQ(s.ranges[i], static_cast<double>(d.as_int64()) / 1000.0) << i;
    EXPECT_EQ(*s.distances_mm[i], d.as_int64());
  }
}

// ---- 7. Invalid-distance encoding (REP 117), never 0 --------------------------------------------
TEST(Schema, InvalidDistanceEncoding) {
  json::value m = board_scan();
  const char *reasons[] = {"echo_timeout", "too_far", "too_near", "no_echo", "echo_stuck_high", "servo_fault", "missing"};
  for (std::size_t i = 0; i < 7; ++i) {
    sample(m, i)["valid"] = false;
    sample(m, i)["distance_mm"] = nullptr;
    sample(m, i)["failure_reason"] = reasons[i];
  }
  sample(m, 7)["distance_mm"] = 2500;  // valid flag but beyond range_max -> too_far
  sample(m, 8)["distance_mm"] = 10;    // valid flag but below range_min -> too_near
  const auto s = ScanValidator().validate(m);
  EXPECT_EQ(s.ranges[0], std::numeric_limits<double>::infinity());
  EXPECT_EQ(s.ranges[1], std::numeric_limits<double>::infinity());
  EXPECT_EQ(s.ranges[2], -std::numeric_limits<double>::infinity());
  for (int i : {3, 4, 5, 6}) EXPECT_TRUE(std::isnan(s.ranges[i])) << i;
  EXPECT_EQ(s.failure_reasons[7], "too_far");
  EXPECT_EQ(s.ranges[7], std::numeric_limits<double>::infinity());
  EXPECT_EQ(s.failure_reasons[8], "too_near");
  EXPECT_EQ(s.ranges[8], -std::numeric_limits<double>::infinity());
  for (int i = 0; i < 9; ++i) {
    EXPECT_FALSE(s.distances_mm[i].has_value()) << i;
    EXPECT_NE(s.ranges[i], 0.0) << i;
  }
  EXPECT_EQ(s.valid_count, 1);  // only slot 10 left (slot 9 is echo_timeout in the fixture)
}

// ---- 8. Duplicate / stale scan ids, session-aware -------------------------------------------------
TEST(Schema, DuplicateAndStaleScanIdsPerSession) {
  ScanValidator v;
  json::value m = board_scan();
  m.as_object()["scan_id"] = 5;
  EXPECT_EQ(rejection(v, m), "accepted");
  EXPECT_EQ(rejection(v, m), "duplicate_scan_id");
  m.as_object()["scan_id"] = 4;
  EXPECT_EQ(rejection(v, m), "duplicate_scan_id");
  m.as_object()["scan_id"] = 6;
  EXPECT_EQ(rejection(v, m), "accepted");
  m.as_object()["session_id"] = "app-restarted";
  m.as_object()["scan_id"] = 1;
  EXPECT_EQ(rejection(v, m), "accepted") << "a new session restarts numbering";
  m.as_object()["session_id"] = "fixture-session";
  m.as_object()["scan_id"] = 6;
  EXPECT_EQ(rejection(v, m), "duplicate_scan_id") << "the old session is still remembered";
}

TEST(Schema, SessionMemoryIsBounded) {
  ValidatorConfig cfg;
  cfg.max_sessions = 4;
  ScanValidator v(cfg);
  json::value m = board_scan();
  for (int i = 0; i < 100; ++i) {
    m.as_object()["session_id"] = "s" + std::to_string(i);
    EXPECT_EQ(rejection(v, m), "accepted");
  }
  EXPECT_EQ(rejection(v, m), "duplicate_scan_id");  // the newest session is remembered
}

// ---- 9. Out-of-order samples are re-ordered by sample_index ---------------------------------------
TEST(Schema, OutOfOrderSamplesReordered) {
  json::value m = board_scan();
  auto &samples = m.at("samples").as_array();
  std::reverse(samples.begin(), samples.end());
  const auto s = ScanValidator().validate(m);
  EXPECT_FALSE(s.was_ordered);
  const auto ordered = ScanValidator().validate(board_scan());
  for (std::size_t i = 0; i < 11; ++i) expect_same_double(ordered.ranges[i], s.ranges[i], std::to_string(i));
}

// ---- 10. Incomplete scans: structurally short -> rejected; board-flagged incomplete -> NaN slots ---
TEST(Schema, IncompleteScans) {
  json::value short_scan = board_scan();
  short_scan.at("samples").as_array().pop_back();
  short_scan.as_object()["sample_count"] = 10;
  EXPECT_EQ(rejection(short_scan), "sample_count");

  json::value flagged = board_scan();  // all 11 slots present, the board marked 4 as missing
  flagged.as_object()["complete"] = false;
  for (std::size_t i = 7; i < 11; ++i) {
    sample(flagged, i)["valid"] = false;
    sample(flagged, i)["distance_mm"] = nullptr;
    sample(flagged, i)["failure_reason"] = "missing";
    sample(flagged, i)["offset_ms"] = nullptr;
  }
  const auto s = ScanValidator().validate(flagged);
  EXPECT_FALSE(s.complete);
  for (std::size_t i = 7; i < 11; ++i) {
    EXPECT_TRUE(std::isnan(s.ranges[i]));
    EXPECT_EQ(s.failure_reasons[i], "missing");
  }
  EXPECT_EQ(s.valid_count, 7);
}

// ---- 11. Malformed JSON ----------------------------------------------------------------------
TEST(Schema, MalformedJson) {
  std::string error;
  EXPECT_FALSE(parse_json_text("{not json", &error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(parse_json_text(R"({"type":"scan","samples":[1,2)"));
  EXPECT_FALSE(parse_json_text(""));
  EXPECT_FALSE(parse_json_text(std::string(100, '[') + std::string(100, ']'))) << "nesting depth is bounded";
  EXPECT_TRUE(parse_json_text(R"({"type":"heartbeat"})"));
  EXPECT_EQ(rejection(json::parse("[1,2,3]")), "not_a_scan");
  EXPECT_EQ(rejection(json::parse(R"("scan")")), "not_a_scan");
}

// ---- 12. Schema version ----------------------------------------------------------------------
TEST(Schema, SchemaVersion) {
  json::value m = board_scan();
  m.as_object()["schema_version"] = 2;
  EXPECT_EQ(rejection(m), "schema_version");
  m.as_object()["schema_version"] = "1";
  EXPECT_EQ(rejection(m), "schema_version");
  m.as_object()["schema_version"] = true;  // stricter than Python (True == 1): never coerced
  EXPECT_EQ(rejection(m), "schema_version");
  m.as_object().erase("schema_version");
  EXPECT_EQ(rejection(m), "schema_version");
  m.as_object()["schema_version"] = 1.0;
  EXPECT_EQ(rejection(m), "accepted");
}

// ---- Geometry must be the radar's -75 deg / 15 deg fan (explicit check in the C++ receiver) -------
TEST(Schema, GeometryMustMatchExpectedFan) {
  json::value m = board_scan();
  m.at("geometry").as_object()["start_deg"] = -60;
  for (std::size_t i = 0; i < 11; ++i) sample(m, i)["angle_deg"] = -60 + 15 * static_cast<int>(i);
  EXPECT_EQ(rejection(m), "geometry_mismatch");

  json::value m2 = board_scan();
  m2.at("geometry").as_object()["step_deg"] = 14;
  for (std::size_t i = 0; i < 11; ++i) sample(m2, i)["angle_deg"] = -75 + 14 * static_cast<int>(i);
  EXPECT_EQ(rejection(m2), "geometry_mismatch");

  json::value m3 = board_scan();
  m3.at("geometry").as_object()["start_deg"] = -75.2;  // within the 0.5 deg tolerance
  EXPECT_EQ(rejection(m3), "accepted");
}

TEST(Schema, SampleFieldTypesAreChecked) {
  json::value m = board_scan();
  sample(m, 4)["sample_index"] = true;
  EXPECT_EQ(rejection(m), "bad_index");
  json::value m2 = board_scan();
  sample(m2, 4)["angle_deg"] = nullptr;  // the Python validator raised TypeError here
  EXPECT_EQ(rejection(m2), "bad_sample");
  json::value m3 = board_scan();
  m3.at("geometry").as_object()["count"] = "11";
  EXPECT_EQ(rejection(m3), "bad_geometry");
}

TEST(Schema, RecordedPoweredCaptureAllAccepted) {
  const json::value cap = load("recorded_powered_capture_1.json");
  ScanValidator v;
  int valid = 0, scans = 0;
  for (const auto &scan : cap.at("scans").as_array()) {
    const auto s = v.validate(scan);
    valid += s.valid_count;
    ++scans;
    EXPECT_TRUE(s.complete);
  }
  EXPECT_EQ(scans, 10);
  EXPECT_EQ(valid, 110);  // TEST_REPORT §5.2 capture A: 110/110 valid
}

// ---- Hello validation ---------------------------------------------------------------------
TEST(Schema, HelloValidation) {
  const json::value live = load("board_live_capture_20261201.json");
  const HelloInfo ok = check_hello(live.at("hello"), ValidatorConfig{});
  EXPECT_TRUE(ok.problems.empty());
  EXPECT_EQ(ok.server, "radar-ros2 (Arduino UNO Q)");
  EXPECT_EQ(ok.summary, "11 samples from -75 deg step 15 deg");

  json::value bad = live.at("hello");
  bad.at("geometry").as_object()["count"] = 10;
  bad.at("geometry").as_object()["step_deg"] = 10;
  bad.as_object()["schema_version"] = 2;
  const HelloInfo b = check_hello(bad, ValidatorConfig{});
  EXPECT_EQ(b.problems.size(), 3u);

  EXPECT_FALSE(check_hello(json::parse("[]"), ValidatorConfig{}).problems.empty());
  EXPECT_TRUE(check_hello(json::parse(R"({"type":"hello"})"), ValidatorConfig{}).problems.empty())
      << "missing geometry is tolerated (scans are validated individually)";
}

TEST(Schema, MessageTypes) {
  EXPECT_EQ(message_type(json::parse(R"({"type":"scan"})")), MessageType::kScan);
  EXPECT_EQ(message_type(json::parse(R"({"type":"hello"})")), MessageType::kHello);
  EXPECT_EQ(message_type(json::parse(R"({"type":"heartbeat"})")), MessageType::kHeartbeat);
  EXPECT_EQ(message_type(json::parse(R"({"type":"pong"})")), MessageType::kOther);
  EXPECT_EQ(message_type(json::parse(R"({"type":5})")), MessageType::kOther);
  EXPECT_EQ(message_type(json::parse("42")), MessageType::kOther);
}

TEST(Schema, PythonCompatibleFormatting) {
  EXPECT_EQ(python_float_repr(1796126654.59), "1796126654.59");
  EXPECT_EQ(python_float_repr(1796126654.0), "1796126654.0");
  EXPECT_EQ(python_float_repr(1.0), "1.0");
  EXPECT_EQ(python_float_repr(0.1), "0.1");
  EXPECT_EQ(python_float_repr(-2.5), "-2.5");
  EXPECT_EQ(python_float_repr(1e16), "1e+16");
  EXPECT_EQ(python_float_repr(1e15), "1000000000000000.0");
  EXPECT_EQ(python_float_repr(0.0001), "0.0001");
  EXPECT_EQ(python_float_repr(1e-05), "1e-05");
  EXPECT_EQ(python_float_repr(1.5e-07), "1.5e-07");
  EXPECT_EQ(python_float_repr(0.0), "0.0");
  EXPECT_EQ(python_str(json::value(nullptr)), "None");
  EXPECT_EQ(python_str(json::value(true)), "True");
  EXPECT_EQ(kv_str(json::value(nullptr)), "");
  EXPECT_EQ(kv_str(json::value(1325)), "1325");
}
