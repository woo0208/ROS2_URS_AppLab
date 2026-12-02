#include "mock_scan.hpp"
#include "urs_rpc.hpp"

#include <msgpack.hpp>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

// 공식 RPC 프레이밍과 가상 MCU 스냅샷을 제공한다. 실제 Router/센서는 필요하지 않다.
// 기본 모드는 PROJECT01 펌웨어, --urs 모드는 PROJECT02 펌웨어(urs_rpc.hpp를 그대로 사용)를
// 녹화된 실측 스캔으로 흉내 낸다: fake_router SOCKET --urs REPLAY.txt [--speed X] [--loop]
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

// 녹화 파일 한 줄 = 한 스캔: period_ms sweep_ms 다음에 슬롯마다 status distance_mm offset_ms.
struct RecordedScan {
  std::uint32_t period_ms = 0;
  std::uint32_t sweep_ms = 0;
  std::vector<std::array<std::int64_t, 3>> slots;
};

std::vector<RecordedScan> load_replay(const std::string & path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot open replay file " + path);
  }
  std::vector<RecordedScan> scans;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream fields(line);
    RecordedScan scan;
    fields >> scan.period_ms >> scan.sweep_ms;
    std::array<std::int64_t, 3> slot{};
    while (fields >> slot[0] >> slot[1] >> slot[2]) {
      scan.slots.push_back(slot);
    }
    if (static_cast<int>(scan.slots.size()) != urs::kCount) {
      throw std::runtime_error("replay line with " + std::to_string(scan.slots.size()) + " slots");
    }
    scans.push_back(scan);
  }
  if (scans.empty()) {
    throw std::runtime_error("empty replay file " + path);
  }
  return scans;
}

// PROJECT02 펌웨어처럼 스캔이 스스로 끝난다. RPC가 올 때 경과 시간까지의 스캔을 서버에 넣는다.
struct UrsDevice {
  std::vector<RecordedScan> scans;
  double speed = 1.0;
  bool loop = false;
  urs::ScanSnapshotServer server;
  std::size_t released = 0;
  double next_done_ms = 0.0;
  const Clock::time_point epoch = Clock::now();

  std::uint32_t now_ms() const {
    return static_cast<std::uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - epoch).count());
  }

  void advance() {
    const double now = now_ms();
    while (next_done_ms <= now && (loop || released < scans.size())) {
      const auto & scan = scans[released % scans.size()];
      for (int i = 0; i < urs::kCount; ++i) {
        server.add_sample(i, static_cast<std::int32_t>(scan.slots[i][0]),
                          static_cast<std::int32_t>(scan.slots[i][1]),
                          static_cast<std::uint32_t>(scan.slots[i][2]));
      }
      const auto done = static_cast<std::uint32_t>(next_done_ms);
      server.complete_scan(done - scan.sweep_ms, done, scan.period_ms);
      ++released;
      next_done_ms += std::max(50.0, scan.period_ms / speed);
    }
  }

  bool handle(int fd, const msgpack::object & request) {
    const auto rpc = request.as<
        std::tuple<int, std::uint32_t, std::string, std::vector<std::int32_t>>>();
    const auto & [type, id, method, args] = rpc;
    if (type != 0) {
      throw std::runtime_error("RPC request type");
    }
    advance();
    if (method == "$/reset" && args.empty()) {
      return reply(fd, id, true);
    }
    if (method == scan_method && args.size() == 1) {
      return reply(fd, id, server.scan_status(args[0], now_ms()));
    }
    if (method == read_method && args.size() == 2) {
      return reply(fd, id, server.read_samples(args[0], args[1]));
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
  UrsDevice urs_device;
  bool urs_mode = false;
  for (int i = 2; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--urs" && i + 1 < argc) {
      urs_device.scans = load_replay(argv[++i]);
      urs_mode = true;
    } else if (arg == "--speed" && i + 1 < argc) {
      urs_device.speed = std::stod(argv[++i]);
    } else if (arg == "--loop") {
      urs_device.loop = true;
    }
  }
  if (urs_mode) {
    urs_device.next_done_ms = urs_device.now_ms() + urs_device.scans.front().sweep_ms;
    std::cout << "URS mode: " << urs_device.scans.size() << " recorded scans, speed x" << urs_device.speed
              << std::endl;
  }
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
        if (unpacker.next(request) &&
            !(urs_mode ? urs_device.handle(fd, request.get()) : device.handle(fd, request.get()))) {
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
