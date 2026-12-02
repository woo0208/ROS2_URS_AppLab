// Reconnecting WebSocket client for the UNO Q radar stream (Boost.Beast, ROS-independent).
// All network I/O runs on one private Asio thread; callbacks are invoked on that thread.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace radar_ros2_pc {

enum class ConnectionState { kConnecting, kConnected, kDisconnected };
const char *to_string(ConnectionState state);  // "CONNECTING" / "CONNECTED" / "DISCONNECTED"

enum class ClientEvent {
  kConnected,       // handshake completed (detail: URI)
  kConnectFailed,   // resolve / TCP connect / opening handshake failed or timed out
  kConnectionLost,  // read error after the handshake (peer closed, reset, keep-alive timeout, too big)
  kDataTimeout,     // no data message for data_timeout_s: the client closes and reconnects
};

struct WsClientOptions {
  std::string host = "192.168.0.194";
  uint16_t port = 8765;
  std::string path = "/radar";
  double connect_timeout_s = 5.0;  // resolve + TCP connect + opening handshake
  double data_timeout_s = 3.0;     // no text/binary message (scan or 1 Hz heartbeat) -> reconnect
  double reconnect_min_s = 1.0;    // back-off: starts here, doubles after each failure ...
  double reconnect_max_s = 5.0;    // ... capped here; reset to the minimum after a successful connect
  double ping_interval_s = 5.0;    // keep-alive ping after this much silence; link fails after twice that
  double close_timeout_s = 2.0;    // closing handshake limit
  std::size_t max_message_bytes = 1u << 20;
  std::string user_agent = "radar_ros2_pc-receiver (Boost.Beast)";
};

struct WsClientCallbacks {
  std::function<void(ConnectionState)> on_state;          // only on change
  std::function<void(std::string &&text)> on_message;     // one complete text or binary frame
  std::function<void(ClientEvent, const std::string &detail)> on_event;
};

struct WsClientStats {
  uint64_t attempts = 0;
  uint64_t connects = 0;
  uint64_t disconnects = 0;
  uint64_t messages = 0;
  uint64_t bytes = 0;
  uint64_t data_timeouts = 0;
  uint64_t pings_received = 0;  // from the server (answered automatically)
  uint64_t pongs_received = 0;  // answers to our keep-alive pings
};

class RadarWsClient {
public:
  RadarWsClient(WsClientOptions options, WsClientCallbacks callbacks);
  ~RadarWsClient();  // stop()
  RadarWsClient(const RadarWsClient &) = delete;
  RadarWsClient &operator=(const RadarWsClient &) = delete;

  void start();  // starts the I/O thread; a client is started at most once
  // Idempotent. Sends a close frame if connected, then joins the I/O thread. Bounded by
  // close_timeout_s + 1 s even if the peer never answers.
  void stop();

  std::string uri() const;
  ConnectionState state() const;
  WsClientStats stats() const;

  class Impl;  // public only so the per-connection session can call back into it

private:
  std::unique_ptr<Impl> impl_;
};

}  // namespace radar_ros2_pc
