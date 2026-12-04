#include "mock_scan.hpp"

#include <msgpack.hpp>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>

// 공식 RPC 프레이밍과 가상 MCU 스냅샷을 제공한다. 실제 Router/센서는 필요하지 않다.
namespace {
using namespace radar;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

template<class Result>
bool reply(int fd, std::uint32_t id, const Result & data) {
  msgpack::sbuffer buffer;
  msgpack::pack(buffer, std::make_tuple(1, id, msgpack::type::nil_t{}, data));
  // 스트림 수신기가 짧게 분할된 응답도 조립하는지 확인한다.
  for (std::size_t i = 0; i < buffer.size(); ++i) {
    if (send(fd, buffer.data() + i, 1, MSG_NOSIGNAL) != 1) {
      return false;
    }
    if (i == 0) {
      std::this_thread::sleep_for(2ms);
    }
  }
  return true;
}

struct MockDevice {
  int active = 0;
  bool inject_timeout = false;
  Clock::time_point started;
  const Clock::time_point epoch = Clock::now();

  bool handle(int fd, const msgpack::object & request) {
    const auto rpc = request.as<
        std::tuple<int, std::uint32_t, std::string, std::vector<std::int32_t>>>();
    const auto & [type, id, method, args] = rpc;
    if (type != 0) {
      throw std::runtime_error("RPC request type");
    }
    if (method == "$/reset" && args.empty()) {
      return reply(fd, id, true);
    }
    if (method == scan_method && args.size() == 1) {
      if (args[0] == 0) {
        auto metadata = mock_metadata(0, 0);
        metadata[status] = busy;
        return reply(fd, id, metadata);
      }
      if (active != args[0]) {
        active = args[0];
        started = Clock::now();
      }
      const auto tick = std::chrono::duration_cast<std::chrono::milliseconds>(started - epoch);
      const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - started);
      auto metadata = mock_metadata(active, tick.count());
      metadata[age_ms] = age.count();
      metadata[status] = age.count() < mock_sweep_ms ? pending : ready;
      return reply(fd, id, metadata);
    }
    if (method == read_method && args.size() == 2) {
      if (inject_timeout && args[1] == chunk_capacity) {
        // 묶음 일부 수신 후 응답을 한 번 잃어도 같은 스캔만 발행되는지 확인한다.
        inject_timeout = false;
        std::this_thread::sleep_for(230ms);
        std::cout << "injected RPC timeout during scan " << active << std::endl;
        return false;
      }
      return reply(fd, id, args[0] == active ? mock_chunk(active, args[1]) : Chunk{});
    }
    throw std::runtime_error("unexpected RPC method or arguments");
  }
};
}  // namespace

int main(int argc, char ** argv) {
  if (argc < 2 || std::strlen(argv[1]) >= sizeof(sockaddr_un{}.sun_path)) {
    return 2;
  }
  const int listener = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  std::strcpy(address.sun_path, argv[1]);
  if (listener < 0 ||
      bind(listener, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0 ||
      listen(listener, 4) < 0) {
    perror("fake Router listen");
    return 1;
  }

  MockDevice device;
  device.inject_timeout = argc > 2 && std::string(argv[2]) == "--timeout";
  while (true) {
    const int fd = accept(listener, nullptr, nullptr);
    if (fd < 0) {
      perror("fake Router accept");
      return 1;
    }
    msgpack::unpacker unpacker;
    msgpack::object_handle request;
    try {
      while (true) {
        unpacker.reserve_buffer(256);
        const auto n = recv(fd, unpacker.buffer(), 256, 0);
        if (n <= 0) {
          break;
        }
        unpacker.buffer_consumed(n);
        if (unpacker.next(request) && !device.handle(fd, request.get())) {
          break;
        }
      }
    } catch (const std::exception & error) {
      std::cerr << error.what() << '\n';
      close(fd);
      return 1;
    }
    close(fd);
  }
}
