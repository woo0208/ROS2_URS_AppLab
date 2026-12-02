// The production rclcpp node RadarWsReceiver, in-process against a test WebSocket server and a
// probe node over real DDS: /scan contract, scan_info join, QoS of every endpoint, connection
// status (incl. late joiners), reconnection, timeouts, diagnostics, rejection counters, shutdown.
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <optional>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <boost/json.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "radar_ros2_pc/radar_ws_receiver.hpp"
#include "radar_ros2_pc/scan_conversion.hpp"
#include "ws_test_server.hpp"

using namespace radar_ros2_pc;
using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticArray;
using sensor_msgs::msg::LaserScan;
using test_support::TestWsServer;
using test_support::wait_until;
namespace json = boost::json;

namespace {
constexpr double kDeg = M_PI / 180.0;

json::value load(const std::string &name) {
  std::ifstream f(std::string(RADAR_FIXTURES) + "/" + name);
  std::stringstream ss;
  ss << f.rdbuf();
  return json::parse(ss.str());
}

std::string board_hello() { return json::serialize(load("board_live_capture_20261201.json").at("hello")); }

std::string scan_text(int64_t scan_id, const std::string &session = "fixture-session") {
  json::value m = load("board_assembler_scan.json");
  m.as_object()["scan_id"] = scan_id;
  m.as_object()["session_id"] = session;
  return json::serialize(m);
}

std::map<std::string, std::string> values(const diagnostic_msgs::msg::DiagnosticStatus &st) {
  std::map<std::string, std::string> out;
  for (const auto &kv : st.values) out[kv.key] = kv.value;
  return out;
}

struct Probe {
  explicit Probe(const std::string &name) : node(std::make_shared<rclcpp::Node>(name)) {
    scan_sub = node->create_subscription<LaserScan>("/scan", rclcpp::SensorDataQoS(), [this](LaserScan::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex);
      scans.push_back(*m);
    });
    info_sub = node->create_subscription<DiagnosticArray>("/radar/scan_info", rclcpp::QoS(50).reliable(),
                                                          [this](DiagnosticArray::SharedPtr m) {
                                                            std::lock_guard<std::mutex> lock(mutex);
                                                            infos.push_back(*m);
                                                          });
    conn_sub = node->create_subscription<std_msgs::msg::String>(
        "/radar/connection_status", rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::SharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex);
          states.push_back(m->data);
        });
    diag_sub = node->create_subscription<DiagnosticArray>("/diagnostics", rclcpp::QoS(10),
                                                          [this](DiagnosticArray::SharedPtr m) {
                                                            std::lock_guard<std::mutex> lock(mutex);
                                                            for (const auto &st : m->status) {
                                                              if (st.name == "radar/ws_receiver") diags.push_back(st);
                                                            }
                                                          });
  }
  std::size_t scan_count() {
    std::lock_guard<std::mutex> lock(mutex);
    return scans.size();
  }
  std::size_t state_count(const std::string &s) {
    std::lock_guard<std::mutex> lock(mutex);
    return static_cast<std::size_t>(std::count(states.begin(), states.end(), s));
  }
  std::optional<diagnostic_msgs::msg::DiagnosticStatus> last_diag() {
    std::lock_guard<std::mutex> lock(mutex);
    if (diags.empty()) return std::nullopt;
    return diags.back();
  }

  rclcpp::Node::SharedPtr node;
  std::mutex mutex;
  std::vector<LaserScan> scans;
  std::vector<DiagnosticArray> infos;
  std::vector<std::string> states;
  std::vector<diagnostic_msgs::msg::DiagnosticStatus> diags;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr info_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr conn_sub;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr diag_sub;
};

class ReceiverNode : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void start(uint16_t port, std::vector<rclcpp::Parameter> extra = {}) {
    std::vector<rclcpp::Parameter> params = {
        {"board_host", "127.0.0.1"}, {"board_port", static_cast<int>(port)}, {"data_timeout_s", 2.0},
        {"connect_timeout_s", 1.0},  {"reconnect_min_s", 0.1},              {"reconnect_max_s", 0.3},
        {"close_timeout_s", 0.5}};
    for (auto &p : extra) params.push_back(p);
    static int counter = 0;
    probe = std::make_unique<Probe>("receiver_probe_" + std::to_string(++counter));
    receiver = std::make_shared<RadarWsReceiver>(rclcpp::NodeOptions().parameter_overrides(params));
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(receiver);
    executor->add_node(probe->node);
    // A flag instead of executor->cancel(): cancel() issued before spin() has started is lost.
    spinning = true;
    spinner = std::thread([this] {
      while (spinning) executor->spin_once(std::chrono::milliseconds(20));
    });
  }

  void TearDown() override {
    spinning = false;
    if (spinner.joinable()) spinner.join();
    if (receiver) receiver->stop();
    receiver.reset();
    probe.reset();
    executor.reset();
  }

  bool scan_matched() {
    return wait_until([&] { return probe->scan_sub->get_publisher_count() >= 1; }, 5s);
  }

  std::unique_ptr<Probe> probe;
  std::shared_ptr<RadarWsReceiver> receiver;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::atomic<bool> spinning{false};
  std::thread spinner;
};
}  // namespace

// 3-7. Valid scan -> /scan with the production contract; scan_info joined by stamp.
TEST_F(ReceiverNode, PublishesValidScanWithContract) {
  TestWsServer server;
  server.set_greeting({board_hello()});
  start(server.port());
  ASSERT_TRUE(wait_until([&] { return probe->state_count("CONNECTED") >= 1; }, 5s));
  ASSERT_TRUE(scan_matched());
  server.send(scan_text(1));
  ASSERT_TRUE(wait_until([&] { return probe->scan_count() >= 1; }, 5s));
  ASSERT_TRUE(wait_until([&] {
    std::lock_guard<std::mutex> lock(probe->mutex);
    return !probe->infos.empty();
  }, 5s));

  std::lock_guard<std::mutex> lock(probe->mutex);
  const LaserScan &s = probe->scans.front();
  const json::value fixture = load("board_assembler_scan.json");
  EXPECT_EQ(s.header.frame_id, "radar_link");
  ASSERT_EQ(s.ranges.size(), 11u);
  EXPECT_FLOAT_EQ(s.angle_min, static_cast<float>(-75 * kDeg));
  EXPECT_FLOAT_EQ(s.angle_max, static_cast<float>(75 * kDeg));
  EXPECT_FLOAT_EQ(s.angle_increment, static_cast<float>(15 * kDeg));
  EXPECT_NEAR(s.angle_min + 5 * s.angle_increment, 0.0, 1e-6);
  EXPECT_NEAR(s.angle_min + 10 * s.angle_increment, s.angle_max, 1e-6);
  EXPECT_FLOAT_EQ(s.range_min, 0.02f);
  EXPECT_FLOAT_EQ(s.range_max, 2.0f);
  EXPECT_FLOAT_EQ(s.scan_time, static_cast<float>(fixture.at("period_ms").as_int64() / 1000.0));
  EXPECT_GT(s.time_increment, 0.0f);
  EXPECT_TRUE(s.intensities.empty());
  for (std::size_t i = 0; i < 11; ++i) {
    const auto &smp = fixture.at("samples").as_array()[i].as_object();
    if (smp.at("valid").as_bool()) {
      EXPECT_EQ(s.ranges[i], static_cast<float>(smp.at("distance_mm").as_int64() / 1000.0)) << i;
    } else {
      EXPECT_EQ(std::string(smp.at("failure_reason").as_string()), "echo_timeout");
      EXPECT_EQ(s.ranges[i], std::numeric_limits<float>::infinity()) << i;
    }
  }
  const DiagnosticArray &info = probe->infos.front();
  EXPECT_EQ(info.header.stamp, s.header.stamp) << "scan_info and /scan share one stamp";
  const auto kv = values(info.status.front());
  EXPECT_EQ(info.status.front().name, "radar/scan");
  EXPECT_EQ(kv.at("scan_id"), "1");
  EXPECT_EQ(kv.at("session_id"), "fixture-session");
  EXPECT_EQ(kv.at("sample_count"), "11");
  EXPECT_EQ(kv.at("valid_count"), "10");
  EXPECT_EQ(kv.at("server"), "radar-ros2 (Arduino UNO Q)");
}

// 18. QoS of every receiver endpoint, read back from the ROS graph.
TEST_F(ReceiverNode, EndpointQos) {
  TestWsServer server;
  start(server.port());
  ASSERT_TRUE(wait_until([&] { return probe->node->get_publishers_info_by_topic("/scan").size() == 1; }, 5s));
  auto one = [&](const std::string &topic) {
    auto infos = probe->node->get_publishers_info_by_topic(topic);
    EXPECT_EQ(infos.size(), 1u) << topic;
    EXPECT_EQ(infos.at(0).node_name(), "radar_ws_receiver");
    return infos.at(0).qos_profile();
  };
  const auto scan = one("/scan");
  EXPECT_EQ(scan.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(scan.durability(), rclcpp::DurabilityPolicy::Volatile);
  const auto conn = one("/radar/connection_status");
  EXPECT_EQ(conn.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(conn.durability(), rclcpp::DurabilityPolicy::TransientLocal);
  EXPECT_EQ(one("/radar/scan_info").reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(one("/diagnostics").reliability(), rclcpp::ReliabilityPolicy::Reliable);
}

// 13 + 19. Connection status sequence, late joiners, reconnection with data afterwards.
TEST_F(ReceiverNode, ConnectionStatusAndReconnection) {
  TestWsServer server;
  server.set_greeting({board_hello()});
  start(server.port());
  ASSERT_TRUE(wait_until([&] { return probe->state_count("CONNECTED") == 1; }, 5s));
  {
    // Depth-1 transient local: a subscriber that matches late gets the latest state only.
    std::lock_guard<std::mutex> lock(probe->mutex);
    EXPECT_TRUE(probe->states.front() == "CONNECTING" || probe->states.front() == "CONNECTED");
  }
  // A late subscriber still gets the current state.
  std::vector<std::string> late;
  std::mutex late_mutex;
  auto late_sub = probe->node->create_subscription<std_msgs::msg::String>(
      "/radar/connection_status", rclcpp::QoS(1).reliable().transient_local(),
      [&](std_msgs::msg::String::SharedPtr m) {
        std::lock_guard<std::mutex> lock(late_mutex);
        late.push_back(m->data);
      });
  ASSERT_TRUE(wait_until([&] {
    std::lock_guard<std::mutex> lock(late_mutex);
    return !late.empty() && late.back() == "CONNECTED";
  }, 5s));

  server.close_all(false);
  ASSERT_TRUE(wait_until([&] { return probe->state_count("DISCONNECTED") >= 1; }, 5s));
  ASSERT_TRUE(wait_until([&] { return probe->state_count("CONNECTED") >= 2; }, 5s));
  ASSERT_TRUE(scan_matched());
  server.send(scan_text(2));
  ASSERT_TRUE(wait_until([&] { return probe->scan_count() >= 1; }, 5s)) << "no /scan after reconnection";
  ASSERT_TRUE(wait_until([&] {
    auto d = probe->last_diag();
    return d && values(*d).at("connects") == "2" && values(*d).at("disconnects") == "1";
  }, 5s));
}

// 2, 8, 11, 12, 20. Malformed and invalid messages are rejected, counted and do not stop the stream.
TEST_F(ReceiverNode, RejectionsAndDiagnostics) {
  TestWsServer server;
  server.set_greeting({board_hello()});
  start(server.port());
  ASSERT_TRUE(wait_until([&] { return probe->state_count("CONNECTED") >= 1; }, 5s));
  ASSERT_TRUE(scan_matched());
  server.send(scan_text(10));
  server.send("{not json");
  json::value v2 = json::parse(scan_text(11));
  v2.as_object()["schema_version"] = 2;
  server.send(json::serialize(v2));
  server.send(scan_text(10));  // duplicate
  json::value short_scan = json::parse(scan_text(12));
  short_scan.at("samples").as_array().pop_back();
  server.send(json::serialize(short_scan));
  server.send(R"({"type":"heartbeat","mcu_alive":true,"last_valid_count":10})");
  server.send(R"({"type":"something_else"})");
  server.send(scan_text(13));
  ASSERT_TRUE(wait_until([&] { return probe->scan_count() >= 2; }, 5s));
  ASSERT_TRUE(wait_until([&] {
    auto d = probe->last_diag();
    return d && values(*d).at("scans_published") == "2" && values(*d).at("heartbeats") == "1";
  }, 5s));
  const auto d = *probe->last_diag();
  const auto kv = values(d);
  EXPECT_EQ(d.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(d.message, "CONNECTED");
  EXPECT_EQ(kv.at("state"), "CONNECTED");
  EXPECT_EQ(kv.at("rejected"), "{'bad_json': 1, 'schema_version': 1, 'duplicate_scan_id': 1, 'sample_count': 1}");
  EXPECT_EQ(kv.at("messages"), "9");  // hello + 8
  EXPECT_EQ(kv.at("mcu_alive"), "True");
  EXPECT_EQ(kv.at("board_last_valid_count"), "10");
  EXPECT_EQ(kv.at("hello_compatible"), "true");
  EXPECT_EQ(kv.at("hello_server"), "radar-ros2 (Arduino UNO Q)");
  EXPECT_NE(kv.at("implementation").find("rclcpp"), std::string::npos);
  EXPECT_FALSE(kv.at("last_message_age_s").empty());
  EXPECT_EQ(d.hardware_id, receiver->uri());
  std::lock_guard<std::mutex> lock(probe->mutex);
  EXPECT_EQ(probe->scans.size(), 2u) << "only the two valid scans are published";
}

TEST_F(ReceiverNode, IncompatibleHelloIsReported) {
  TestWsServer server;
  json::value hello = json::parse(board_hello());
  hello.at("geometry").as_object()["count"] = 7;
  server.set_greeting({json::serialize(hello)});
  start(server.port());
  ASSERT_TRUE(wait_until([&] {
    auto d = probe->last_diag();
    return d && values(*d).at("hello_compatible") == "false";
  }, 5s));
}

// 15. Data timeout -> DISCONNECTED -> reconnect.
TEST_F(ReceiverNode, DataTimeoutReconnects) {
  TestWsServer server;
  server.set_greeting({board_hello()});
  start(server.port(), {{"data_timeout_s", 0.5}});
  ASSERT_TRUE(wait_until([&] { return probe->state_count("DISCONNECTED") >= 1; }, 5s));
  ASSERT_TRUE(wait_until([&] { return probe->state_count("CONNECTED") >= 2; }, 5s));
  ASSERT_TRUE(wait_until([&] {
    auto d = probe->last_diag();
    return d && std::stoi(values(*d).at("data_timeouts")) >= 1;
  }, 5s));
}

// 14. Connection timeout: never CONNECTED, diagnostics ERROR, keeps retrying.
TEST_F(ReceiverNode, ConnectTimeoutKeepsRetrying) {
  TestWsServer server(TestWsServer::Mode::kSilentTcp);
  start(server.port(), {{"connect_timeout_s", 0.3}});
  ASSERT_TRUE(wait_until([&] { return probe->state_count("DISCONNECTED") >= 2; }, 5s));
  ASSERT_TRUE(wait_until([&] {
    auto d = probe->last_diag();
    return d && std::stoi(values(*d).at("connect_attempts")) >= 2;
  }, 5s));
  EXPECT_EQ(probe->state_count("CONNECTED"), 0u);
  EXPECT_EQ(probe->last_diag()->level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
}

// 16 + 17. stop() is bounded and nothing is published afterwards.
TEST_F(ReceiverNode, StopIsCleanAndBounded) {
  TestWsServer server;
  server.set_greeting({board_hello()});
  start(server.port());
  ASSERT_TRUE(wait_until([&] { return probe->state_count("CONNECTED") >= 1; }, 5s));
  ASSERT_TRUE(scan_matched());
  server.send(scan_text(1));
  ASSERT_TRUE(wait_until([&] { return probe->scan_count() >= 1; }, 5s));
  const auto t0 = std::chrono::steady_clock::now();
  receiver->stop();
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), 1.5);
  receiver->stop();  // idempotent
  EXPECT_TRUE(wait_until([&] { return server.open_connections() == 0; }, 2s));
  const std::size_t before = probe->scan_count();
  server.send(scan_text(2));
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(probe->scan_count(), before);
}

// Optional identity static TF <tf_parent_frame> -> radar_link (so RViz2's Fixed Frame exists).
TEST_F(ReceiverNode, StaticTfOnlyWhenConfigured) {
  TestWsServer server;
  start(server.port());
  ASSERT_TRUE(wait_until([&] { return probe->node->get_publishers_info_by_topic("/scan").size() == 1; }, 5s));
  EXPECT_TRUE(probe->node->get_publishers_info_by_topic("/tf_static").empty()) << "off by default";
  TearDown();

  start(server.port(), {{"tf_parent_frame", "base_link"}});
  std::vector<tf2_msgs::msg::TFMessage> tf;
  std::mutex tf_mutex;
  auto sub = probe->node->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(1).reliable().transient_local(), [&](tf2_msgs::msg::TFMessage::SharedPtr m) {
        std::lock_guard<std::mutex> lock(tf_mutex);
        tf.push_back(*m);
      });
  ASSERT_TRUE(wait_until([&] {
    std::lock_guard<std::mutex> lock(tf_mutex);
    return !tf.empty();
  }, 5s));
  std::lock_guard<std::mutex> lock(tf_mutex);
  const auto &t = tf.front().transforms.at(0);
  EXPECT_EQ(t.header.frame_id, "base_link");
  EXPECT_EQ(t.child_frame_id, "radar_link");
  EXPECT_EQ(t.transform.translation.x, 0.0);
  EXPECT_EQ(t.transform.translation.y, 0.0);
  EXPECT_EQ(t.transform.translation.z, 0.0);
  EXPECT_EQ(t.transform.rotation.w, 1.0);  // identity: measurements stay in radar_link unchanged
}

TEST(ReceiverParams, InvalidParametersAreRejected) {
  rclcpp::init(0, nullptr);
  auto make = [](std::vector<rclcpp::Parameter> p) {
    return std::make_shared<RadarWsReceiver>(rclcpp::NodeOptions().parameter_overrides(std::move(p)));
  };
  EXPECT_THROW(make({{"board_port", 0}}), std::invalid_argument);
  EXPECT_THROW(make({{"data_timeout_s", -1.0}}), std::invalid_argument);
  EXPECT_THROW(make({{"reconnect_min_s", 2.0}, {"reconnect_max_s", 1.0}}), std::invalid_argument);
  EXPECT_THROW(make({{"board_path", "radar"}}), std::invalid_argument);
  EXPECT_THROW(make({{"data_timeout_s", "three"}}), std::invalid_argument);
  EXPECT_THROW(make({{"tf_parent_frame", "radar_link"}}), std::invalid_argument);
  // Integers where doubles are expected are accepted (YAML "3" vs "3.0"), as in the Python node.
  auto node = make({{"board_host", "127.0.0.1"}, {"board_port", test_support::unused_port()}, {"data_timeout_s", 3}});
  EXPECT_EQ(node->uri().rfind("ws://127.0.0.1:", 0), 0u);
  node->stop();
  node.reset();
  rclcpp::shutdown();
}

// Conversion: one LaserScan slot per sample, values copied 1:1 (no interpolation).
TEST(ScanConversion, LaserScanAndScanInfo) {
  const json::value fixture = load("board_assembler_scan.json");
  const ValidatedScan v = ScanValidator().validate(fixture);
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 7;
  const LaserScan s = to_laser_scan(v, "radar_link", 0.02, 2.0, stamp);
  ASSERT_EQ(s.ranges.size(), v.ranges.size());
  for (std::size_t i = 0; i < s.ranges.size(); ++i) {
    if (std::isnan(v.ranges[i])) {
      EXPECT_TRUE(std::isnan(s.ranges[i]));
    } else {
      EXPECT_EQ(s.ranges[i], static_cast<float>(v.ranges[i]));
    }
  }
  EXPECT_EQ(s.header.stamp.sec, 7);
  const DiagnosticArray info = to_scan_info(v, "radar_link", stamp, "srv");
  ASSERT_EQ(info.status.size(), 1u);
  EXPECT_EQ(info.status[0].values.size(), 13u);  // 12 original keys + server
  EXPECT_EQ(info.status[0].values.back().key, "server");
  EXPECT_EQ(info.status[0].level, diagnostic_msgs::msg::DiagnosticStatus::OK);
}
