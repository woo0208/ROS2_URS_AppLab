#include "radar_ros2_pc/ws_client.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <future>
#include <mutex>
#include <thread>

#include <boost/asio/executor_work_guard.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>

namespace radar_ros2_pc {
namespace {
namespace asio = boost::asio;
namespace beast = boost::beast;
namespace websocket = beast::websocket;
namespace http = beast::http;
using tcp = asio::ip::tcp;

std::chrono::steady_clock::duration secs(double s) {
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(s));
}

std::string fmt_s(double s) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.1f", s);
  return buf;
}

std::string describe(const beast::error_code &ec) {
  return ec.message() + " (" + ec.category().name() + ":" + std::to_string(ec.value()) + ")";
}

enum class Phase { kConnect, kRead };
}  // namespace

const char *to_string(ConnectionState state) {
  switch (state) {
    case ConnectionState::kConnecting: return "CONNECTING";
    case ConnectionState::kConnected: return "CONNECTED";
    default: return "DISCONNECTED";
  }
}

class Session;

class RadarWsClient::Impl {
public:
  Impl(WsClientOptions options, WsClientCallbacks callbacks)
      : opts_(std::move(options)), cbs_(std::move(callbacks)), work_(asio::make_work_guard(ioc_)),
        retry_timer_(ioc_), delay_s_(opts_.reconnect_min_s), done_future_(done_.get_future()) {}
  ~Impl() { stop(); }

  void start() {
    std::lock_guard<std::mutex> lock(lifecycle_);
    if (started_) return;
    started_ = true;
    asio::post(ioc_, [this] { begin_attempt(); });
    thread_ = std::thread([this] { run(); });
  }

  void stop() {
    std::lock_guard<std::mutex> lock(lifecycle_);
    if (!started_ || stopped_) return;
    stopped_ = true;
    asio::post(ioc_, [this] { shutdown_on_io(); });
    // Normally the close handshake finishes quickly; never wait longer than its limit + 1 s.
    if (done_future_.wait_for(secs(opts_.close_timeout_s + 1.0)) != std::future_status::ready) ioc_.stop();
    thread_.join();
  }

  // --- called on the I/O thread by Session ---
  void session_connected() {
    ++connects_;
    delay_s_ = opts_.reconnect_min_s;
    set_state(ConnectionState::kConnected);
    event(ClientEvent::kConnected, uri());
  }
  void session_finished(bool was_connected);
  void deliver(std::string &&text) {
    ++messages_;
    bytes_ += text.size();
    if (!cbs_.on_message) return;
    try {
      cbs_.on_message(std::move(text));
    } catch (...) {  // a faulty consumer must never stop the network thread
    }
  }
  void event(ClientEvent e, const std::string &detail) {
    if (!cbs_.on_event) return;
    try {
      cbs_.on_event(e, detail);
    } catch (...) {
    }
  }
  void count_ping() { ++pings_received_; }
  void count_pong() { ++pongs_received_; }
  void count_data_timeout() { ++data_timeouts_; }
  const WsClientOptions &options() const { return opts_; }

  std::string uri() const { return "ws://" + opts_.host + ":" + std::to_string(opts_.port) + opts_.path; }
  ConnectionState state() const { return state_.load(); }
  WsClientStats stats() const {
    WsClientStats s;
    s.attempts = attempts_;
    s.connects = connects_;
    s.disconnects = disconnects_;
    s.messages = messages_;
    s.bytes = bytes_;
    s.data_timeouts = data_timeouts_;
    s.pings_received = pings_received_;
    s.pongs_received = pongs_received_;
    return s;
  }

  asio::io_context ioc_;  // declared before every I/O object, destroyed after them

private:
  void run() {
    for (;;) {
      try {
        ioc_.run();
        break;
      } catch (const std::exception &e) {
        event(ClientEvent::kConnectionLost, std::string("internal error: ") + e.what());
      }
    }
    done_.set_value();
  }
  void begin_attempt();
  void shutdown_on_io();
  void set_state(ConnectionState s) {
    const ConnectionState previous = state_.exchange(s);
    if (previous == s && state_reported_) return;
    state_reported_ = true;
    if (!cbs_.on_state) return;
    try {
      cbs_.on_state(s);
    } catch (...) {
    }
  }

  WsClientOptions opts_;
  WsClientCallbacks cbs_;
  asio::executor_work_guard<asio::io_context::executor_type> work_;
  asio::steady_timer retry_timer_;
  std::shared_ptr<Session> session_;
  double delay_s_;
  bool stopping_ = false;        // I/O thread only
  bool state_reported_ = false;  // I/O thread only
  std::atomic<ConnectionState> state_{ConnectionState::kDisconnected};
  std::atomic<uint64_t> attempts_{0}, connects_{0}, disconnects_{0}, messages_{0}, bytes_{0}, data_timeouts_{0},
      pings_received_{0}, pongs_received_{0};

  std::mutex lifecycle_;
  bool started_ = false;
  bool stopped_ = false;
  std::thread thread_;
  std::promise<void> done_;
  std::future<void> done_future_;

  friend class Session;
};

// One connection attempt and, if it succeeds, the connection itself. Every handler holds a
// shared_ptr to its session, so a late completion from an old connection can never touch a new one.
class Session : public std::enable_shared_from_this<Session> {
public:
  explicit Session(RadarWsClient::Impl &owner)
      : owner_(owner), opts_(owner.options()), resolver_(owner.ioc_), ws_(owner.ioc_), connect_timer_(owner.ioc_),
        data_timer_(owner.ioc_) {}

  void start() {
    auto self = shared_from_this();
    connect_timer_.expires_after(secs(opts_.connect_timeout_s));
    connect_timer_.async_wait([self](const beast::error_code &ec) {
      if (!ec) self->on_connect_timeout();
    });
    resolver_.async_resolve(opts_.host, std::to_string(opts_.port),
                            [self](const beast::error_code &ec, tcp::resolver::results_type results) {
                              self->on_resolve(ec, std::move(results));
                            });
  }

  // stop(): close frame if connected, otherwise abort the attempt.
  void shutdown() { begin_close(); }

private:
  void on_connect_timeout() {
    if (connected_ || finished_ || closing_) return;
    timed_out_ = true;
    fail(Phase::kConnect, beast::error::timeout);  // does not wait for a hanging resolver
  }

  void on_resolve(beast::error_code ec, tcp::resolver::results_type results) {
    if (finished_) return;
    if (!ec && closing_) ec = asio::error::operation_aborted;
    if (ec) return fail(Phase::kConnect, ec);
    beast::get_lowest_layer(ws_).async_connect(
        results, [self = shared_from_this()](const beast::error_code &e, const tcp::endpoint &) {
          self->on_tcp_connect(e);
        });
  }

  void on_tcp_connect(beast::error_code ec) {
    if (finished_) return;
    if (!ec && closing_) ec = asio::error::operation_aborted;
    if (ec) return fail(Phase::kConnect, ec);
    beast::error_code ignored;
    beast::get_lowest_layer(ws_).socket().set_option(tcp::no_delay(true), ignored);
    ws_.set_option(websocket::stream_base::decorator(
        [ua = opts_.user_agent](websocket::request_type &req) { req.set(http::field::user_agent, ua); }));
    ws_.read_message_max(opts_.max_message_bytes);
    ws_.async_handshake(opts_.host + ":" + std::to_string(opts_.port), opts_.path,
                        [self = shared_from_this()](const beast::error_code &e) { self->on_handshake(e); });
  }

  void on_handshake(beast::error_code ec) {
    if (finished_) return;
    if (!ec && closing_) ec = asio::error::operation_aborted;
    if (ec) return fail(Phase::kConnect, ec);
    connect_timer_.cancel();
    beast::get_lowest_layer(ws_).expires_never();  // the websocket timeouts below take over
    websocket::stream_base::timeout t;
    t.handshake_timeout = secs(opts_.close_timeout_s);    // also bounds the closing handshake
    t.idle_timeout = secs(2.0 * opts_.ping_interval_s);   // ping after half of it, fail after all of it
    t.keep_alive_pings = true;
    ws_.set_option(t);
    ws_.control_callback([this](websocket::frame_type kind, beast::string_view) {
      if (kind == websocket::frame_type::ping) owner_.count_ping();
      if (kind == websocket::frame_type::pong) owner_.count_pong();
    });
    connected_ = true;
    owner_.session_connected();
    arm_data_timer();
    do_read();
  }

  void do_read() {
    ws_.async_read(buffer_, [self = shared_from_this()](const beast::error_code &ec, std::size_t) {
      self->on_read(ec);
    });
  }

  void on_read(const beast::error_code &ec) {
    if (ec) return fail(Phase::kRead, ec);
    std::string text = beast::buffers_to_string(buffer_.data());
    buffer_.consume(buffer_.size());
    if (!closing_) {
      arm_data_timer();
      owner_.deliver(std::move(text));
    }
    do_read();  // while closing, keep reading until the peer's close frame (error::closed) arrives
  }

  void arm_data_timer() {
    const uint64_t generation = ++data_generation_;
    data_timer_.expires_after(secs(opts_.data_timeout_s));
    data_timer_.async_wait([self = shared_from_this(), generation](const beast::error_code &ec) {
      if (!ec && generation == self->data_generation_) self->on_data_timeout();
    });
  }

  void on_data_timeout() {
    if (finished_ || closing_) return;
    owner_.count_data_timeout();
    owner_.event(ClientEvent::kDataTimeout, "no message for " + fmt_s(opts_.data_timeout_s) + " s");
    begin_close();
  }

  void begin_close() {
    if (closing_ || finished_) return;
    closing_ = true;
    ++data_generation_;
    data_timer_.cancel();
    if (connected_ && ws_.is_open()) {
      // The pending read completes with error::closed (or timeout) and ends the session.
      ws_.async_close(websocket::close_code::normal, [self = shared_from_this()](const beast::error_code &) {});
    } else {
      fail(Phase::kConnect, asio::error::operation_aborted);
    }
  }

  void close_socket() {
    beast::error_code ec;
    resolver_.cancel();
    auto &socket = beast::get_lowest_layer(ws_).socket();
    socket.shutdown(tcp::socket::shutdown_both, ec);
    socket.close(ec);
  }

  void fail(Phase phase, const beast::error_code &ec) {
    if (finished_) return;
    finished_ = true;
    ++data_generation_;
    connect_timer_.cancel();
    data_timer_.cancel();
    if (!closing_) {
      if (phase == Phase::kConnect) {
        owner_.event(ClientEvent::kConnectFailed,
                     timed_out_ ? "timed out after " + fmt_s(opts_.connect_timeout_s) + " s" : describe(ec));
      } else {
        owner_.event(ClientEvent::kConnectionLost, describe(ec));
      }
    }
    close_socket();
    owner_.session_finished(connected_);
  }

  RadarWsClient::Impl &owner_;
  const WsClientOptions &opts_;
  tcp::resolver resolver_;
  websocket::stream<beast::tcp_stream> ws_;
  asio::steady_timer connect_timer_;
  asio::steady_timer data_timer_;
  beast::flat_buffer buffer_;
  uint64_t data_generation_ = 0;
  bool connected_ = false;
  bool closing_ = false;
  bool finished_ = false;
  bool timed_out_ = false;
};

void RadarWsClient::Impl::begin_attempt() {
  if (stopping_) return;
  ++attempts_;
  set_state(ConnectionState::kConnecting);
  session_ = std::make_shared<Session>(*this);
  session_->start();
}

void RadarWsClient::Impl::session_finished(bool was_connected) {
  if (was_connected) ++disconnects_;
  session_.reset();
  set_state(ConnectionState::kDisconnected);
  if (stopping_) return;
  retry_timer_.expires_after(secs(delay_s_));
  retry_timer_.async_wait([this](const beast::error_code &ec) {
    if (!ec) begin_attempt();
  });
  delay_s_ = std::min(opts_.reconnect_max_s, delay_s_ * 2.0);
}

void RadarWsClient::Impl::shutdown_on_io() {
  stopping_ = true;
  retry_timer_.cancel();
  if (auto session = session_) session->shutdown();  // local copy: finishing resets session_
  work_.reset();  // run() returns once the last connection has finished closing
}

RadarWsClient::RadarWsClient(WsClientOptions options, WsClientCallbacks callbacks)
    : impl_(std::make_unique<Impl>(std::move(options), std::move(callbacks))) {}

RadarWsClient::~RadarWsClient() {
  if (impl_) impl_->stop();
}

void RadarWsClient::start() { impl_->start(); }
void RadarWsClient::stop() { impl_->stop(); }
std::string RadarWsClient::uri() const { return impl_->uri(); }
ConnectionState RadarWsClient::state() const { return impl_->state(); }
WsClientStats RadarWsClient::stats() const { return impl_->stats(); }

}  // namespace radar_ros2_pc
