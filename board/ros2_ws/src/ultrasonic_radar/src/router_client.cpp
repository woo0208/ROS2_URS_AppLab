#include "router_client.hpp"

#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <system_error>
#include <tuple>
#include <utility>

namespace radar {
namespace {
using Clock = std::chrono::steady_clock;
constexpr std::size_t response_limit = 1024;

[[noreturn]] void socket_error(const char * operation, int code = errno) {
  throw std::system_error(code, std::generic_category(), operation);
}

// deadline은 호출 전체의 제한 시각이다. EINTR이나 분할 수신으로 제한 시간이 늘어나지 않는다.
void wait_for(int fd, short events, Clock::time_point deadline) {
  while (true) {
    const auto remaining = deadline - Clock::now();
    if (remaining <= Clock::duration::zero()) {
      socket_error("Arduino Router RPC", ETIMEDOUT);
    }
    pollfd item{fd, events, 0};
    const int result = poll(&item, 1, std::chrono::ceil<std::chrono::milliseconds>(remaining).count());
    if (result > 0) {
      // POLLHUP과 입력이 함께 도착하면 recv가 마지막 응답을 먼저 읽는다.
      return;
    }
    if (result == 0) {
      socket_error("Arduino Router RPC", ETIMEDOUT);
    }
    if (errno != EINTR) {
      socket_error("poll");
    }
  }
}
}  // namespace

RouterClient::RouterClient(std::string path, int timeout_ms)
    : path_(std::move(path)), timeout_ms_(timeout_ms) {
  if (path_.empty() || path_.size() >= sizeof(sockaddr_un{}.sun_path) || timeout_ms_ <= 0) {
    throw std::invalid_argument("invalid Router socket path or RPC timeout");
  }
}

RouterClient::~RouterClient() { close_connection(); }

void RouterClient::close_connection() {
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
}

// 공식 형식은 요청 [0, id, method, args], 응답 [1, id, error, result]다.
// Unix 스트림에는 패킷 경계가 없으므로 unpacker에 조각을 추가해 객체가 완성될 때까지 읽는다.
msgpack::object_handle RouterClient::call(const std::string & method,
                                          const std::vector<std::int32_t> & args) {
  const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms_);
  try {
    if (fd_ < 0) {
      fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
      if (fd_ < 0) {
        socket_error("socket");
      }
      sockaddr_un address{};
      address.sun_family = AF_UNIX;
      std::memcpy(address.sun_path, path_.c_str(), path_.size() + 1);
      if (connect(fd_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
        if (errno != EINPROGRESS) {
          socket_error("connect Arduino Router");
        }
        wait_for(fd_, POLLOUT, deadline);
        int code = 0;
        socklen_t len = sizeof(code);
        if (getsockopt(fd_, SOL_SOCKET, SO_ERROR, &code, &len) < 0) {
          socket_error("getsockopt");
        }
        if (code != 0) {
          socket_error("connect Arduino Router", code);
        }
      }
    }

    msgpack::sbuffer request;
    const auto id = ++message_id_;
    msgpack::pack(request, std::make_tuple(0, id, method, args));
    std::size_t sent = 0;
    while (sent < request.size()) {
      wait_for(fd_, POLLOUT, deadline);
      const auto n = send(fd_, request.data() + sent, request.size() - sent, MSG_NOSIGNAL);
      if (n > 0) {
        sent += static_cast<std::size_t>(n);
      } else if (n == 0 || (errno != EINTR && errno != EAGAIN)) {
        socket_error("send Arduino Router", n == 0 ? EPIPE : errno);
      }
    }

    // 배열·문자열 길이를 먼저 제한해 잘못된 데이터의 디코딩 비용을 제한한다.
    const msgpack::unpack_limit limits(64, 0, response_limit, 0, 0, 8);
    msgpack::unpacker unpacker(nullptr, nullptr, response_limit, limits);
    msgpack::object_handle response;
    std::size_t received = 0;
    while (!unpacker.next(response)) {
      if (received == response_limit) {
        throw std::runtime_error("Arduino Router response exceeds size limit");
      }
      wait_for(fd_, POLLIN, deadline);
      unpacker.reserve_buffer(response_limit - received);
      const auto n = recv(fd_, unpacker.buffer(), response_limit - received, 0);
      if (n > 0) {
        received += static_cast<std::size_t>(n);
        unpacker.buffer_consumed(n);
      } else if (n == 0 || (errno != EINTR && errno != EAGAIN)) {
        socket_error("receive Arduino Router", n == 0 ? ECONNRESET : errno);
      }
    }
    const auto & value = response.get();
    if (unpacker.nonparsed_size() != 0 || value.type != msgpack::type::ARRAY ||
        value.via.array.size != 4 || value.via.array.ptr[0].as<int>() != 1 ||
        value.via.array.ptr[1].as<std::uint32_t>() != id) {
      throw std::runtime_error("unexpected Arduino Router response");
    }
    if (!value.via.array.ptr[2].is_nil()) {
      throw std::runtime_error("Arduino Router RPC error: " + std::to_string(id) + " (" + method + ")");
    }
    // result 자체를 반환하되 받은 객체를 소유하는 zone을 함께 이동한다.
    msgpack::object result = value.via.array.ptr[3];
    return msgpack::object_handle(result, std::move(response.zone()));
  } catch (...) {
    // 응답이 뒤늦게 도착했을 수 있다. 다음 요청은 새 연결로 보내고 같은 scan_id를 유지한다.
    close_connection();
    throw;
  }
}

}  // namespace radar
