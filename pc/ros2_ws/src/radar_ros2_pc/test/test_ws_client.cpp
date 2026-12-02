// RadarWsClient (Boost.Beast) against an in-process WebSocket server: connection, message
// delivery, data/connect timeouts, bounded back-off, reconnection, ping/pong, message size limit,
// bounded shutdown in every phase, and thread / file-descriptor cleanup.
#include <gtest/gtest.h>

#include <dirent.h>

#include <chrono>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "radar_ros2_pc/ws_client.hpp"
#include "ws_test_server.hpp"

using namespace radar_ros2_pc;
using namespace std::chrono_literals;
using test_support::TestWsServer;
using test_support::wait_until;
using Clock = std::chrono::steady_clock;

namespace {

struct Recorder {
  mutable std::mutex m;
  std::vector<std::pair<ConnectionState, Clock::time_point>> states;
  std::vector<std::string> messages;
  std::vector<std::pair<ClientEvent, std::string>> events;
  bool throw_in_on_message = false;

  WsClientCallbacks callbacks() {
    WsClientCallbacks c;
    c.on_state = [this](ConnectionState s) {
      std::lock_guard<std::mutex> lock(m);
      states.emplace_back(s, Clock::now());
    };
    c.on_message = [this](std::string &&text) {
      {
        std::lock_guard<std::mutex> lock(m);
        messages.push_back(std::move(text));
      }
      if (throw_in_on_message) throw std::runtime_error("consumer failure");
    };
    c.on_event = [this](ClientEvent e, const std::string &d) {
      std::lock_guard<std::mutex> lock(m);
      events.emplace_back(e, d);
    };
    return c;
  }
  std::size_t count(ConnectionState s) const {
    std::lock_guard<std::mutex> lock(m);
    std::size_t n = 0;
    for (const auto &x : states) n += x.first == s;
    return n;
  }
  std::size_t count(ClientEvent e) const {
    std::lock_guard<std::mutex> lock(m);
    std::size_t n = 0;
    for (const auto &x : events) n += x.first == e;
    return n;
  }
  std::string detail(ClientEvent e) const {
    std::lock_guard<std::mutex> lock(m);
    for (const auto &x : events) {
      if (x.first == e) return x.second;
    }
    return "";
  }
  std::vector<std::string> received() const {
    std::lock_guard<std::mutex> lock(m);
    return messages;
  }
  std::vector<Clock::time_point> connecting_times() const {
    std::lock_guard<std::mutex> lock(m);
    std::vector<Clock::time_point> out;
    for (const auto &x : states) {
      if (x.first == ConnectionState::kConnecting) out.push_back(x.second);
    }
    return out;
  }
};

WsClientOptions local(uint16_t port) {
  WsClientOptions o;
  o.host = "127.0.0.1";
  o.port = port;
  o.connect_timeout_s = 1.0;
  o.data_timeout_s = 3.0;
  o.reconnect_min_s = 0.1;
  o.reconnect_max_s = 0.4;
  o.ping_interval_s = 5.0;
  o.close_timeout_s = 0.5;
  return o;
}

double elapsed_s(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

int thread_count() {
  std::ifstream f("/proc/self/status");
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("Threads:", 0) == 0) return std::stoi(line.substr(8));
  }
  return -1;
}

int fd_count() {
  int n = 0;
  if (DIR *d = opendir("/proc/self/fd")) {
    while (readdir(d)) ++n;
    closedir(d);
  }
  return n;
}
}  // namespace

// 1. Valid WebSocket connection; messages arrive complete and in order; state sequence.
TEST(WsClient, ConnectsAndDeliversMessagesInOrder) {
  TestWsServer server;
  server.set_greeting({R"({"type":"hello"})"});
  Recorder rec;
  RadarWsClient client(local(server.port()), rec.callbacks());
  EXPECT_EQ(client.uri(), "ws://127.0.0.1:" + std::to_string(server.port()) + "/radar");
  client.start();
  ASSERT_TRUE(wait_until([&] { return rec.count(ConnectionState::kConnected) == 1; }, 3s));
  for (int i = 0; i < 5; ++i) server.send("m" + std::to_string(i));
  ASSERT_TRUE(wait_until([&] { return rec.received().size() == 6; }, 3s));
  const auto msgs = rec.received();
  EXPECT_EQ(msgs[0], R"({"type":"hello"})");
  for (int i = 0; i < 5; ++i) EXPECT_EQ(msgs[i + 1], "m" + std::to_string(i));
  {
    std::lock_guard<std::mutex> lock(rec.m);
    EXPECT_EQ(rec.states.front().first, ConnectionState::kConnecting);
  }
  EXPECT_EQ(client.state(), ConnectionState::kConnected);
  EXPECT_EQ(rec.count(ClientEvent::kConnected), 1u);
  const auto st = client.stats();
  EXPECT_EQ(st.connects, 1u);
  EXPECT_EQ(st.messages, 6u);
  client.stop();
  EXPECT_EQ(client.state(), ConnectionState::kDisconnected);
}

TEST(WsClient, BinaryFramesAreDeliveredAsText) {
  TestWsServer server;
  Recorder rec;
  RadarWsClient client(local(server.port()), rec.callbacks());
  client.start();
  ASSERT_TRUE(wait_until([&] { return client.state() == ConnectionState::kConnected; }, 3s));
  server.send(R"({"type":"heartbeat"})", true);
  ASSERT_TRUE(wait_until([&] { return rec.received().size() == 1; }, 3s));
  EXPECT_EQ(rec.received()[0], R"({"type":"heartbeat"})");
}

// 15. Data timeout: a silent but connected server is abandoned and the client reconnects.
TEST(WsClient, DataTimeoutClosesAndReconnects) {
  TestWsServer server;
  server.set_greeting({R"({"type":"hello"})"});
  Recorder rec;
  auto o = local(server.port());
  o.data_timeout_s = 0.3;
  RadarWsClient client(o, rec.callbacks());
  const auto t0 = Clock::now();
  client.start();
  ASSERT_TRUE(wait_until([&] { return rec.count(ClientEvent::kDataTimeout) >= 1; }, 3s));
  EXPECT_GE(elapsed_s(t0), 0.3);
  EXPECT_LT(elapsed_s(t0), 2.0);
  ASSERT_TRUE(wait_until([&] { return rec.count(ConnectionState::kConnected) >= 2; }, 3s)) << "no reconnection";
  EXPECT_GE(server.handshakes(), 2);
  EXPECT_GE(rec.count(ConnectionState::kDisconnected), 1u);
  EXPECT_GE(client.stats().data_timeouts, 1u);
  EXPECT_EQ(rec.count(ClientEvent::kConnectionLost), 0u) << "a timeout is not reported as a lost link";
}

TEST(WsClient, RegularMessagesPreventDataTimeout) {
  TestWsServer server;
  Recorder rec;
  auto o = local(server.port());
  o.data_timeout_s = 0.4;
  RadarWsClient client(o, rec.callbacks());
  client.start();
  ASSERT_TRUE(wait_until([&] { return client.state() == ConnectionState::kConnected; }, 3s));
  for (int i = 0; i < 15; ++i) {  // 1.5 s of 10 Hz "heartbeats", well past the 0.4 s timeout
    server.send(R"({"type":"heartbeat"})");
    std::this_thread::sleep_for(100ms);
  }
  EXPECT_EQ(rec.count(ClientEvent::kDataTimeout), 0u);
  EXPECT_EQ(client.stats().connects, 1u);
  EXPECT_EQ(client.state(), ConnectionState::kConnected);
}

// 14. Connection timeout: TCP accepted, opening handshake never answered.
TEST(WsClient, ConnectTimeoutOnUnresponsiveServer) {
  TestWsServer server(TestWsServer::Mode::kSilentTcp);
  Recorder rec;
  auto o = local(server.port());
  o.connect_timeout_s = 0.4;
  RadarWsClient client(o, rec.callbacks());
  const auto t0 = Clock::now();
  client.start();
  ASSERT_TRUE(wait_until([&] { return rec.count(ClientEvent::kConnectFailed) >= 1; }, 3s));
  EXPECT_GE(elapsed_s(t0), 0.35);
  EXPECT_LT(elapsed_s(t0), 1.5);
  EXPECT_NE(rec.detail(ClientEvent::kConnectFailed).find("timed out"), std::string::npos)
      << rec.detail(ClientEvent::kConnectFailed);
  ASSERT_TRUE(wait_until([&] { return rec.count(ClientEvent::kConnectFailed) >= 2; }, 3s)) << "no retry";
  EXPECT_EQ(rec.count(ConnectionState::kConnected), 0u);
  EXPECT_GE(server.accepted(), 2);
}

// 13. Communication loss with nothing listening: retries with a doubling, capped back-off (no busy loop).
TEST(WsClient, RefusedConnectionRetriesWithBoundedBackoff) {
  Recorder rec;
  auto o = local(test_support::unused_port());
  o.reconnect_min_s = 0.1;
  o.reconnect_max_s = 0.4;
  RadarWsClient client(o, rec.callbacks());
  client.start();
  ASSERT_TRUE(wait_until([&] { return rec.connecting_times().size() >= 7; }, 5s));
  const auto t = rec.connecting_times();
  std::vector<double> gaps;
  for (std::size_t i = 1; i < t.size(); ++i) gaps.push_back(std::chrono::duration<double>(t[i] - t[i - 1]).count());
  EXPECT_NEAR(gaps[0], 0.1, 0.08);
  EXPECT_NEAR(gaps[1], 0.2, 0.08);
  for (std::size_t i = 2; i < gaps.size(); ++i) EXPECT_NEAR(gaps[i], 0.4, 0.1) << "gap " << i;
  EXPECT_EQ(rec.count(ConnectionState::kConnected), 0u);
  EXPECT_GE(rec.count(ClientEvent::kConnectFailed), 6u);
}

// 13. Reconnection after the server drops the link (abruptly, then gracefully); back-off is reset.
TEST(WsClient, ReconnectsAfterServerDrop) {
  TestWsServer server;
  server.set_greeting({R"({"type":"hello"})"});
  Recorder rec;
  RadarWsClient client(local(server.port()), rec.callbacks());
  client.start();
  ASSERT_TRUE(wait_until([&] { return rec.count(ConnectionState::kConnected) == 1; }, 3s));
  server.close_all(false);
  ASSERT_TRUE(wait_until([&] { return rec.count(ConnectionState::kConnected) == 2; }, 3s));
  EXPECT_GE(rec.count(ClientEvent::kConnectionLost), 1u);
  server.close_all(true);
  ASSERT_TRUE(wait_until([&] { return rec.count(ConnectionState::kConnected) == 3; }, 3s));
  EXPECT_EQ(client.stats().disconnects, 2u);
  server.send("after-reconnect");
  ASSERT_TRUE(wait_until([&] {
    const auto m = rec.received();
    return !m.empty() && m.back() == "after-reconnect";
  }, 3s));
}

// Ping/pong: server pings are answered; idle links get keep-alive pings.
TEST(WsClient, AnswersServerPings) {
  TestWsServer server;
  Recorder rec;
  RadarWsClient client(local(server.port()), rec.callbacks());
  client.start();
  ASSERT_TRUE(wait_until([&] { return client.state() == ConnectionState::kConnected; }, 3s));
  server.ping();
  ASSERT_TRUE(wait_until([&] { return server.pongs_received() >= 1; }, 3s));
  ASSERT_TRUE(wait_until([&] { return client.stats().pings_received >= 1; }, 3s));
  EXPECT_TRUE(rec.received().empty()) << "control frames are not data messages";
}

TEST(WsClient, SendsKeepAlivePingsWhenIdle) {
  TestWsServer server;
  Recorder rec;
  auto o = local(server.port());
  o.ping_interval_s = 0.2;
  o.data_timeout_s = 5.0;
  RadarWsClient client(o, rec.callbacks());
  client.start();
  ASSERT_TRUE(wait_until([&] { return server.pings_received() >= 2; }, 3s));
  ASSERT_TRUE(wait_until([&] { return client.stats().pongs_received >= 1; }, 3s));
  EXPECT_EQ(client.stats().connects, 1u) << "answered keep-alive pings must not drop the link";
}

TEST(WsClient, OversizedMessageDropsConnectionAndIsNotDelivered) {
  TestWsServer server;
  Recorder rec;
  auto o = local(server.port());
  o.max_message_bytes = 1024;
  RadarWsClient client(o, rec.callbacks());
  client.start();
  ASSERT_TRUE(wait_until([&] { return client.state() == ConnectionState::kConnected; }, 3s));
  server.send(std::string(4096, 'x'));
  ASSERT_TRUE(wait_until([&] { return rec.count(ClientEvent::kConnectionLost) >= 1; }, 3s));
  EXPECT_TRUE(rec.received().empty());
  ASSERT_TRUE(wait_until([&] { return rec.count(ConnectionState::kConnected) >= 2; }, 3s));
}

TEST(WsClient, ThrowingConsumerDoesNotStopTheNetworkThread) {
  TestWsServer server;
  Recorder rec;
  rec.throw_in_on_message = true;
  RadarWsClient client(local(server.port()), rec.callbacks());
  client.start();
  ASSERT_TRUE(wait_until([&] { return client.state() == ConnectionState::kConnected; }, 3s));
  for (int i = 0; i < 3; ++i) server.send("x");
  ASSERT_TRUE(wait_until([&] { return rec.received().size() == 3; }, 3s));
  EXPECT_EQ(client.stats().connects, 1u);
}

// 16. Clean shutdown, bounded in every phase.
TEST(WsClient, StopIsBoundedWhileConnected) {
  TestWsServer server;
  Recorder rec;
  RadarWsClient client(local(server.port()), rec.callbacks());
  client.start();
  ASSERT_TRUE(wait_until([&] { return client.state() == ConnectionState::kConnected; }, 3s));
  const auto t0 = Clock::now();
  client.stop();
  EXPECT_LT(elapsed_s(t0), 0.5) << "a responsive peer answers the close frame quickly";
  EXPECT_TRUE(wait_until([&] { return server.open_connections() == 0; }, 2s));
  client.stop();  // idempotent
}

TEST(WsClient, StopIsBoundedWhenPeerNeverAnswersClose) {
  TestWsServer server(TestWsServer::Mode::kWebSocketNoRead);
  Recorder rec;
  RadarWsClient client(local(server.port()), rec.callbacks());  // close_timeout 0.5 s
  client.start();
  ASSERT_TRUE(wait_until([&] { return client.state() == ConnectionState::kConnected; }, 3s));
  const auto t0 = Clock::now();
  client.stop();
  EXPECT_LT(elapsed_s(t0), 0.5 + 1.2);
}

TEST(WsClient, StopIsBoundedWhileConnectingAndDuringBackoff) {
  {
    TestWsServer server(TestWsServer::Mode::kSilentTcp);
    Recorder rec;
    auto o = local(server.port());
    o.connect_timeout_s = 30.0;
    RadarWsClient client(o, rec.callbacks());
    client.start();
    ASSERT_TRUE(wait_until([&] { return server.accepted() >= 1; }, 3s));
    const auto t0 = Clock::now();
    client.stop();
    EXPECT_LT(elapsed_s(t0), 0.5);
  }
  {
    Recorder rec;
    auto o = local(test_support::unused_port());
    o.reconnect_min_s = 30.0;
    o.reconnect_max_s = 30.0;
    RadarWsClient client(o, rec.callbacks());
    client.start();
    ASSERT_TRUE(wait_until([&] { return rec.count(ClientEvent::kConnectFailed) >= 1; }, 3s));
    const auto t0 = Clock::now();
    client.stop();  // must not wait for the 30 s back-off
    EXPECT_LT(elapsed_s(t0), 0.5);
  }
}

TEST(WsClient, DestructorStopsAndUnstartedClientIsHarmless) {
  TestWsServer server;
  {
    Recorder rec;
    RadarWsClient never_started(local(server.port()), rec.callbacks());
  }
  {
    Recorder rec;
    RadarWsClient client(local(server.port()), rec.callbacks());
    client.start();
    ASSERT_TRUE(wait_until([&] { return client.state() == ConnectionState::kConnected; }, 3s));
  }  // destructor joins
  EXPECT_TRUE(wait_until([&] { return server.open_connections() == 0; }, 2s));
}

// 17. Thread safety and resource cleanup: repeated start/stop leaves no threads or sockets behind.
TEST(WsClient, NoThreadOrDescriptorLeaksAcrossCycles) {
  TestWsServer server;
  server.set_greeting({R"({"type":"hello"})"});
  const int threads0 = thread_count();
  const int fds0 = fd_count();
  for (int i = 0; i < 15; ++i) {
    Recorder rec;
    RadarWsClient client(local(server.port()), rec.callbacks());
    client.start();
    ASSERT_TRUE(wait_until([&] { return rec.received().size() == 1; }, 3s)) << "cycle " << i;
    client.stop();
  }
  EXPECT_TRUE(wait_until([&] { return thread_count() == threads0; }, 2s)) << thread_count() << " vs " << threads0;
  EXPECT_TRUE(wait_until([&] { return fd_count() == fds0; }, 2s)) << fd_count() << " vs " << fds0;
  EXPECT_EQ(server.handshakes(), 15);
}
