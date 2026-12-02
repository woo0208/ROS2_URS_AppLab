#include "radar_ros2_pc/radar_ws_receiver.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include "radar_ros2_pc/scan_conversion.hpp"

namespace radar_ros2_pc {
namespace {
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;

constexpr const char *kImplementation = "C++17 rclcpp + Boost.Beast/Boost.JSON";

KeyValue kv(const std::string &key, const std::string &value) {
  KeyValue x;
  x.key = key;
  x.value = value;
  return x;
}

// Python dict repr of the rejection counters, e.g. {'sample_count': 2, 'duplicate_scan_id': 1}.
std::string dict_repr(const std::vector<std::pair<std::string, uint64_t>> &items) {
  std::string out = "{";
  for (std::size_t i = 0; i < items.size(); ++i) {
    if (i) out += ", ";
    out += "'" + items[i].first + "': " + std::to_string(items[i].second);
  }
  return out + "}";
}
}  // namespace

RadarWsReceiver::RadarWsReceiver(const rclcpp::NodeOptions &options)
    : Node("radar_ws_receiver", options), steady_clock_(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)) {
  WsClientOptions &c = client_options_;
  c.host = declare_parameter("board_host", std::string("192.168.0.194"));
  const int64_t port = declare_integer("board_port", 8765);
  c.path = declare_parameter("board_path", std::string("/radar"));
  frame_id_ = declare_parameter("frame_id", std::string("radar_link"));
  c.data_timeout_s = declare_number("data_timeout_s", 3.0);
  c.reconnect_min_s = declare_number("reconnect_min_s", 1.0);
  c.reconnect_max_s = declare_number("reconnect_max_s", 5.0);
  c.connect_timeout_s = declare_number("connect_timeout_s", 5.0);
  c.ping_interval_s = declare_number("ping_interval_s", 5.0);
  c.close_timeout_s = declare_number("close_timeout_s", 2.0);
  const int64_t max_bytes = declare_integer("max_message_bytes", 1 << 20);
  ValidatorConfig v;
  v.expected_count = static_cast<int>(declare_integer("expected_sample_count", 11));
  v.expected_start_deg = declare_number("expected_start_deg", -75.0);
  v.expected_step_deg = declare_number("expected_step_deg", 15.0);
  v.angle_tolerance_deg = declare_number("angle_tolerance_deg", 0.5);
  range_min_m_ = v.range_min_m = declare_number("range_min_m", 0.02);
  range_max_m_ = v.range_max_m = declare_number("range_max_m", 2.0);
  const std::string tf_parent = declare_parameter("tf_parent_frame", std::string(""));

  if (c.host.empty() || port < 1 || port > 65535 || c.path.empty() || c.path.front() != '/') {
    throw std::invalid_argument("board_host must be set, board_port in 1..65535, board_path must start with '/'");
  }
  if (!(c.data_timeout_s > 0 && c.connect_timeout_s > 0 && c.reconnect_min_s > 0 &&
        c.reconnect_max_s >= c.reconnect_min_s && c.ping_interval_s > 0 && c.close_timeout_s > 0)) {
    throw std::invalid_argument("timeouts must be > 0 and reconnect_max_s >= reconnect_min_s");
  }
  if (tf_parent == frame_id_) throw std::invalid_argument("tf_parent_frame must differ from frame_id");
  if (v.expected_count < 1 || !(v.range_min_m < v.range_max_m) || v.angle_tolerance_deg < 0 ||
      max_bytes < 1024) {
    throw std::invalid_argument("need expected_sample_count >= 1, range_min_m < range_max_m, "
                                "angle_tolerance_deg >= 0, max_message_bytes >= 1024");
  }
  c.port = static_cast<uint16_t>(port);
  c.max_message_bytes = static_cast<std::size_t>(max_bytes);
  validator_ = ScanValidator(v);

  scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
  info_pub_ = create_publisher<DiagnosticArray>("/radar/scan_info", rclcpp::QoS(50).reliable());
  conn_pub_ = create_publisher<std_msgs::msg::String>("/radar/connection_status",
                                                      rclcpp::QoS(1).reliable().transient_local());
  diag_pub_ = create_publisher<DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
  if (!tf_parent.empty()) {
    // Identity transform so that radar_link exists in TF (RViz2 otherwise reports "Global Status:
    // Warn" for the Fixed Frame). It declares the frame only; radar_link coordinates are unchanged.
    tf_static_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(*this);
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = tf_parent;
    t.child_frame_id = frame_id_;
    t.transform.rotation.w = 1.0;
    tf_static_->sendTransform(t);
  }
  last_stats_log_ = std::chrono::steady_clock::now();
  on_state(ConnectionState::kConnecting);
  diag_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publish_diagnostics(); });

  WsClientCallbacks callbacks;
  callbacks.on_state = [this](ConnectionState s) { on_state(s); };
  callbacks.on_message = [this](std::string &&text) { on_message(std::move(text)); };
  callbacks.on_event = [this](ClientEvent e, const std::string &d) { on_event(e, d); };
  client_ = std::make_unique<RadarWsClient>(client_options_, std::move(callbacks));
  uri_ = client_->uri();
  client_->start();
  RCLCPP_INFO(get_logger(), "Receiving radar stream from %s (data timeout %.1f s) [%s]", uri_.c_str(),
              c.data_timeout_s, kImplementation);
}

RadarWsReceiver::~RadarWsReceiver() { stop(); }

void RadarWsReceiver::stop() {
  if (client_) client_->stop();
}

double RadarWsReceiver::declare_number(const std::string &name, double default_value) {
  rcl_interfaces::msg::ParameterDescriptor d;
  d.dynamic_typing = true;  // accept 3 as well as 3.0, as the Python node did
  const rclcpp::ParameterValue p = declare_parameter(name, rclcpp::ParameterValue(default_value), d);
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) return p.get<double>();
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) return static_cast<double>(p.get<int64_t>());
  throw std::invalid_argument("parameter '" + name + "' must be a number");
}

int64_t RadarWsReceiver::declare_integer(const std::string &name, int64_t default_value) {
  rcl_interfaces::msg::ParameterDescriptor d;
  d.dynamic_typing = true;
  const rclcpp::ParameterValue p = declare_parameter(name, rclcpp::ParameterValue(default_value), d);
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) return p.get<int64_t>();
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE && std::floor(p.get<double>()) == p.get<double>()) {
    return static_cast<int64_t>(p.get<double>());
  }
  throw std::invalid_argument("parameter '" + name + "' must be an integer");
}

template <typename PublisherT, typename MessageT>
void RadarWsReceiver::safe_publish(const PublisherT &publisher, const MessageT &message) {
  // The I/O thread may still deliver while rclcpp shuts down (Ctrl-C): drop instead of throwing.
  if (!rclcpp::ok(get_node_base_interface()->get_context())) return;
  try {
    publisher->publish(message);
  } catch (const std::exception &) {
  }
}

void RadarWsReceiver::on_state(ConnectionState state) {
  const std::string name = to_string(state);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (name == state_) return;
    state_ = name;
  }
  std_msgs::msg::String msg;
  msg.data = name;
  safe_publish(conn_pub_, msg);
}

void RadarWsReceiver::on_event(ClientEvent event, const std::string &detail) {
  switch (event) {
    case ClientEvent::kConnected:
      RCLCPP_INFO(get_logger(), "Connected to %s", uri_.c_str());
      break;
    case ClientEvent::kConnectFailed:
      RCLCPP_WARN_THROTTLE(get_logger(), *steady_clock_, 15000,
                           "Cannot connect to %s: %s. Check that the App is running on the UNO Q, the IP is right "
                           "and port %u is reachable.",
                           uri_.c_str(), detail.c_str(), static_cast<unsigned>(client_options_.port));
      break;
    case ClientEvent::kConnectionLost:
      RCLCPP_WARN(get_logger(), "Connection to %s lost: %s", uri_.c_str(), detail.c_str());
      break;
    case ClientEvent::kDataTimeout:
      RCLCPP_WARN(get_logger(), "No data from %s for %.1f s; reconnecting", uri_.c_str(),
                  client_options_.data_timeout_s);
      break;
  }
}

void RadarWsReceiver::on_message(std::string &&text) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++counters_.messages;
    last_message_at_ = std::chrono::steady_clock::now();
  }
  std::string error;
  const auto message = parse_json_text(text, &error);
  if (!message) {
    reject("bad_json", text.substr(0, 80));
    return;
  }
  try {
    switch (message_type(*message)) {
      case MessageType::kScan: handle_scan(*message); break;
      case MessageType::kHeartbeat: handle_heartbeat(*message); break;
      case MessageType::kHello: handle_hello(*message); break;
      case MessageType::kOther: break;  // e.g. "pong": counted, otherwise ignored
    }
  } catch (const std::exception &e) {  // never let one message take the connection down
    reject("internal_error", e.what());
  }
}

void RadarWsReceiver::reject(const std::string &reason, const std::string &detail) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto &items = counters_.rejected;
    auto it = std::find_if(items.begin(), items.end(), [&](const auto &e) { return e.first == reason; });
    if (it == items.end()) {
      items.emplace_back(reason, 1);
    } else {
      ++it->second;
    }
  }
  RCLCPP_WARN_THROTTLE(get_logger(), *steady_clock_, 2000, "Rejected message (%s): %s", reason.c_str(),
                       detail.c_str());
}

void RadarWsReceiver::handle_scan(const boost::json::value &message) {
  ValidatedScan scan;
  try {
    scan = validator_.validate(message);
  } catch (const ScanRejected &e) {
    reject(e.reason(), e.detail());
    return;
  }
  std::string server;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!scan.was_ordered) ++counters_.out_of_order_reordered;
    if (!scan.complete) ++counters_.incomplete;
    server = hello_server_;
  }
  const builtin_interfaces::msg::Time stamp = now();
  safe_publish(info_pub_, to_scan_info(scan, frame_id_, stamp, server));  // first: monitor joins by stamp
  safe_publish(scan_pub_, to_laser_scan(scan, frame_id_, range_min_m_, range_max_m_, stamp));
  uint64_t published = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    published = ++counters_.scans_published;
  }
  if (published <= 3) {
    RCLCPP_INFO(get_logger(), "Published /scan #%ld: %d/%zu valid", static_cast<long>(scan.scan_id),
                scan.valid_count, scan.ranges.size());
  }
}

void RadarWsReceiver::handle_heartbeat(const boost::json::value &message) {
  const boost::json::object &hb = message.get_object();
  const boost::json::value *alive = hb.if_contains("mcu_alive");
  const boost::json::value *valid = hb.if_contains("last_valid_count");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++counters_.heartbeats;
    heartbeat_mcu_alive_ = alive ? *alive : boost::json::value(nullptr);
    heartbeat_last_valid_count_ = valid ? *valid : boost::json::value(nullptr);
  }
  if (alive && alive->is_bool() && !alive->get_bool()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *steady_clock_, 10000,
                         "Board reports the MCU is silent (no samples); check the sketch");
  }
}

void RadarWsReceiver::handle_hello(const boost::json::value &message) {
  const HelloInfo hello = check_hello(message, validator_.config());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    hello_server_ = hello.server;
    hello_session_ = hello.session_id;
    hello_compatible_ = hello.problems.empty() ? "true" : "false";
  }
  RCLCPP_INFO(get_logger(), "Server hello: %s session=%s geometry=%s", hello.server.c_str(),
              hello.session_id.c_str(), hello.summary.c_str());
  for (const auto &problem : hello.problems) RCLCPP_ERROR(get_logger(), "%s", problem.c_str());
}

void RadarWsReceiver::publish_diagnostics() {
  const WsClientStats net = client_ ? client_->stats() : WsClientStats{};
  DiagnosticArray arr;
  arr.header.stamp = now();
  DiagnosticStatus st;
  std::string stats_line;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    st.level = state_ == "CONNECTED" ? DiagnosticStatus::OK : DiagnosticStatus::ERROR;
    st.name = "radar/ws_receiver";
    st.hardware_id = uri_;
    st.message = state_;
    std::string age;
    if (last_message_at_) {
      const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - *last_message_at_).count();
      age = python_float_repr(std::round(s * 100.0) / 100.0);
    }
    const auto &c = counters_;
    // Same keys and order as the original receiver, then additions.
    st.values = {kv("uri", uri_),
                 kv("state", state_),
                 kv("last_message_age_s", age),
                 kv("mcu_alive", kv_str(heartbeat_mcu_alive_)),
                 kv("board_last_valid_count", kv_str(heartbeat_last_valid_count_)),
                 kv("connects", std::to_string(net.connects)),
                 kv("disconnects", std::to_string(net.disconnects)),
                 kv("messages", std::to_string(c.messages)),
                 kv("scans_published", std::to_string(c.scans_published)),
                 kv("heartbeats", std::to_string(c.heartbeats)),
                 kv("rejected", dict_repr(c.rejected)),
                 kv("out_of_order_reordered", std::to_string(c.out_of_order_reordered)),
                 kv("incomplete", std::to_string(c.incomplete)),
                 kv("implementation", kImplementation),
                 kv("connect_attempts", std::to_string(net.attempts)),
                 kv("data_timeouts", std::to_string(net.data_timeouts)),
                 kv("ws_pings_received", std::to_string(net.pings_received)),
                 kv("ws_pongs_received", std::to_string(net.pongs_received)),
                 kv("hello_server", hello_server_),
                 kv("hello_session_id", hello_session_),
                 kv("hello_compatible", hello_compatible_)};
    const auto t = std::chrono::steady_clock::now();
    if (t - last_stats_log_ > std::chrono::seconds(30)) {
      last_stats_log_ = t;
      stats_line = "state=" + state_ + " connects=" + std::to_string(net.connects) + " disconnects=" +
                   std::to_string(net.disconnects) + " messages=" + std::to_string(c.messages) +
                   " scans_published=" + std::to_string(c.scans_published) + " heartbeats=" +
                   std::to_string(c.heartbeats) + " rejected=" + dict_repr(c.rejected) +
                   " out_of_order_reordered=" + std::to_string(c.out_of_order_reordered) +
                   " incomplete=" + std::to_string(c.incomplete);
    }
  }
  arr.status.push_back(std::move(st));
  diag_pub_->publish(arr);
  if (!stats_line.empty()) RCLCPP_INFO(get_logger(), "Receiver stats: %s", stats_line.c_str());
}

}  // namespace radar_ros2_pc
