// Test-only WebSocket server (Boost.Beast) on 127.0.0.1 with controllable faults, running on its
// own Asio thread. Used by test_ws_client and test_receiver_node.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>

namespace test_support {
namespace asio = boost::asio;
namespace beast = boost::beast;
namespace websocket = beast::websocket;
using tcp = asio::ip::tcp;

template <typename Pred>
bool wait_until(Pred pred, std::chrono::milliseconds timeout) {
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return pred();
}

// A localhost port with nothing listening on it (connection refused).
inline uint16_t unused_port() {
  asio::io_context ioc;
  tcp::acceptor a(ioc, tcp::endpoint(asio::ip::make_address("127.0.0.1"), 0));
  return a.local_endpoint().port();
}

class TestWsServer {
public:
  enum class Mode {
    kWebSocket,        // normal server: greeting, then whatever the test sends
    kSilentTcp,        // accepts TCP but never answers the HTTP upgrade (opening handshake hangs)
    kWebSocketNoRead,  // completes the handshake but never reads (a close frame is never answered)
  };

  explicit TestWsServer(Mode mode = Mode::kWebSocket) : mode_(mode), acceptor_(ioc_), work_(asio::make_work_guard(ioc_)) {
    const tcp::endpoint ep(asio::ip::make_address("127.0.0.1"), 0);
    acceptor_.open(ep.protocol());
    acceptor_.set_option(asio::socket_base::reuse_address(true));
    acceptor_.bind(ep);
    acceptor_.listen();
    port_ = acceptor_.local_endpoint().port();
    do_accept();
    thread_ = std::thread([this] { ioc_.run(); });
  }
  ~TestWsServer() { shutdown(); }

  void shutdown() {
    if (!thread_.joinable()) return;
    asio::post(ioc_, [this] {
      beast::error_code ec;
      acceptor_.close(ec);
      for (auto &c : conns_) c->hard_close();
      conns_.clear();
      raw_.clear();
      work_.reset();
    });
    thread_.join();
  }

  uint16_t port() const { return port_; }
  // Frames sent to every new connection right after the handshake (e.g. the hello message).
  void set_greeting(std::vector<std::string> frames) {
    std::lock_guard<std::mutex> lock(mutex_);
    greeting_ = std::move(frames);
  }
  void send(std::string text, bool binary = false) {
    asio::post(ioc_, [this, text = std::move(text), binary] {
      for (auto &c : conns_) c->send(text, binary);
    });
  }
  void ping() {
    asio::post(ioc_, [this] {
      for (auto &c : conns_) c->ping();
    });
  }
  void close_all(bool graceful) {
    asio::post(ioc_, [this, graceful] {
      for (auto &c : conns_) graceful ? c->graceful_close() : c->hard_close();
      if (!graceful) conns_.clear();
      raw_.clear();
    });
  }

  int accepted() const { return accepted_; }      // TCP connections accepted
  int handshakes() const { return handshakes_; }  // WebSocket handshakes completed
  int open_connections() const { return open_; }
  int pings_received() const { return pings_; }
  int pongs_received() const { return pongs_; }

private:
  class Conn : public std::enable_shared_from_this<Conn> {
  public:
    Conn(TestWsServer &server, tcp::socket socket) : server_(server), ws_(std::move(socket)) {}

    void start() {
      ws_.control_callback([this](websocket::frame_type kind, beast::string_view) {
        if (kind == websocket::frame_type::ping) ++server_.pings_;
        if (kind == websocket::frame_type::pong) ++server_.pongs_;
      });
      ws_.async_accept([self = shared_from_this()](const beast::error_code &ec) {
        if (!ec) self->on_accept();
      });
    }
    void send(const std::string &text, bool binary) {
      if (closed_) return;
      queue_.push_back({text, binary});
      if (!writing_) write_next();
    }
    void ping() {
      if (!closed_ && open_) ws_.async_ping({}, [self = shared_from_this()](const beast::error_code &) {});
    }
    void graceful_close() {
      if (!closed_ && open_) {
        ws_.async_close(websocket::close_code::normal, [self = shared_from_this()](const beast::error_code &) {});
      }
    }
    void hard_close() {
      beast::error_code ec;
      ws_.next_layer().shutdown(tcp::socket::shutdown_both, ec);
      ws_.next_layer().close(ec);
      mark_closed();
    }

  private:
    struct Frame {
      std::string text;
      bool binary;
    };
    void on_accept() {
      open_ = true;
      ++server_.handshakes_;
      ++server_.open_;
      std::vector<std::string> greeting;
      {
        std::lock_guard<std::mutex> lock(server_.mutex_);
        greeting = server_.greeting_;
      }
      for (const auto &g : greeting) send(g, false);
      if (server_.mode_ != Mode::kWebSocketNoRead) do_read();
    }
    void do_read() {
      ws_.async_read(buffer_, [self = shared_from_this()](const beast::error_code &ec, std::size_t) {
        if (ec) {
          self->mark_closed();
          self->server_.forget(self.get());
          return;
        }
        self->buffer_.consume(self->buffer_.size());
        self->do_read();
      });
    }
    void write_next() {
      if (queue_.empty() || closed_) {
        writing_ = false;
        return;
      }
      writing_ = true;
      ws_.binary(queue_.front().binary);
      ws_.async_write(asio::buffer(queue_.front().text),
                      [self = shared_from_this()](const beast::error_code &ec, std::size_t) {
                        self->queue_.pop_front();
                        if (ec) {
                          self->writing_ = false;
                          return;
                        }
                        self->write_next();
                      });
    }
    void mark_closed() {
      if (closed_) return;
      closed_ = true;
      if (open_) --server_.open_;
    }

    TestWsServer &server_;
    websocket::stream<tcp::socket> ws_;
    beast::flat_buffer buffer_;
    std::deque<Frame> queue_;
    bool writing_ = false;
    bool open_ = false;
    bool closed_ = false;
  };

  void do_accept() {
    acceptor_.async_accept([this](const beast::error_code &ec, tcp::socket socket) {
      if (ec) return;
      ++accepted_;
      if (mode_ == Mode::kSilentTcp) {
        raw_.push_back(std::move(socket));
      } else {
        auto c = std::make_shared<Conn>(*this, std::move(socket));
        conns_.push_back(c);
        c->start();
      }
      do_accept();
    });
  }
  void forget(Conn *conn) {
    for (auto it = conns_.begin(); it != conns_.end(); ++it) {
      if (it->get() == conn) {
        conns_.erase(it);
        return;
      }
    }
  }

  Mode mode_;
  asio::io_context ioc_;
  tcp::acceptor acceptor_;
  asio::executor_work_guard<asio::io_context::executor_type> work_;
  uint16_t port_ = 0;
  std::vector<std::shared_ptr<Conn>> conns_;  // I/O thread only
  std::vector<tcp::socket> raw_;              // kSilentTcp sockets, I/O thread only
  std::mutex mutex_;
  std::vector<std::string> greeting_;
  std::atomic<int> accepted_{0}, handshakes_{0}, open_{0}, pings_{0}, pongs_{0};
  std::thread thread_;
};

}  // namespace test_support
