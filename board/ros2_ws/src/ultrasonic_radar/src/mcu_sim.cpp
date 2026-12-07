// mcu_sim: a simulated UNO Q MCU behind an Arduino Router socket, so the board-side radar_node runs
// without hardware (PC demo and recorded-data replay, tests). Scan data come from a .urs.txt file
// (recorded UNO Q scans converted with capture_to_urs, or the synthetic sim/demo.urs.txt); the RPC
// answers come from the firmware's own urs_rpc.hpp, so the node sees exactly what the sketch serves.
//
//   mcu_sim SOCKET --urs FILE [--speed X] [--loop] [--drop-after N --down-time S]
//
// --drop-after N closes the socket after every N released scans for S seconds (router outage).

#include "urs_rpc.hpp"

#include <msgpack.hpp>
#include <signal.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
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

namespace {
using Clock = std::chrono::steady_clock;

struct RecordedScan {
  std::uint32_t period_ms = 0;
  std::uint32_t sweep_ms = 0;
  std::vector<std::array<std::int64_t, 3>> slots;  // status, distance_mm, offset_ms
};

std::vector<RecordedScan> load_scans(const std::string & path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path);
  std::vector<RecordedScan> scans;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream fields(line);
    RecordedScan scan;
    fields >> scan.period_ms >> scan.sweep_ms;
    std::array<std::int64_t, 3> slot{};
    while (fields >> slot[0] >> slot[1] >> slot[2]) scan.slots.push_back(slot);
    if (static_cast<int>(scan.slots.size()) != urs::kCount) {
      throw std::runtime_error(path + ": a line has " + std::to_string(scan.slots.size()) + " slots");
    }
    scans.push_back(scan);
  }
  if (scans.empty()) throw std::runtime_error(path + ": no scans");
  return scans;
}

template<class Result>
bool reply(int fd, std::uint32_t id, const Result & data) {
  msgpack::sbuffer buffer;
  msgpack::pack(buffer, std::make_tuple(1, id, msgpack::type::nil_t{}, data));
  std::size_t sent = 0;
  while (sent < buffer.size()) {
    const auto n = send(fd, buffer.data() + sent, buffer.size() - sent, MSG_NOSIGNAL);
    if (n <= 0) return false;
    sent += static_cast<std::size_t>(n);
  }
  return true;
}

// The MCU scans on its own: scans whose (scaled) end time has passed are fed into the server lazily.
class SimulatedMcu {
public:
  SimulatedMcu(std::vector<RecordedScan> scans, double speed, bool loop)
      : scans_(std::move(scans)), speed_(speed), loop_(loop) {
    next_done_ms_ = now_ms() + scans_.front().sweep_ms;
  }

  std::size_t released() const { return released_; }

  bool handle(int fd, const msgpack::object & request) {
    const auto rpc = request.as<std::tuple<int, std::uint32_t, std::string, std::vector<std::int32_t>>>();
    const auto & [type, id, method, args] = rpc;
    if (type != 0) throw std::runtime_error("RPC request type");
    advance();
    if (method == "$/reset" && args.empty()) return reply(fd, id, true);
    if (method == radar::scan_method && args.size() == 1) return reply(fd, id, server_.scan_status(args[0], now_ms()));
    if (method == radar::read_method && args.size() == 2) return reply(fd, id, server_.read_samples(args[0], args[1]));
    throw std::runtime_error("unexpected RPC method " + method);
  }

  // Feeds every scan the MCU has finished by now (it keeps scanning while nobody reads, e.g. during
  // a router outage; only the newest of them is served afterwards, as on the real firmware).
  void advance() {
    const double now = now_ms();
    while (next_done_ms_ <= now && (loop_ || released_ < scans_.size())) {
      const auto & scan = scans_[released_ % scans_.size()];
      for (int i = 0; i < urs::kCount; ++i) {
        server_.add_sample(i, static_cast<std::int32_t>(scan.slots[i][0]), static_cast<std::int32_t>(scan.slots[i][1]),
                           static_cast<std::uint32_t>(scan.slots[i][2]));
      }
      const auto done = static_cast<std::uint32_t>(next_done_ms_);
      server_.complete_scan(done - scan.sweep_ms, done, scan.period_ms);
      ++released_;
      next_done_ms_ += std::max(50.0, scan.period_ms / speed_);
    }
  }

private:
  std::uint32_t now_ms() const {
    return static_cast<std::uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - epoch_).count());
  }

  std::vector<RecordedScan> scans_;
  double speed_;
  bool loop_;
  urs::ScanSnapshotServer server_;
  const Clock::time_point epoch_ = Clock::now();
  std::size_t released_ = 0;
  double next_done_ms_ = 0.0;
};

volatile std::sig_atomic_t stop_requested = 0;

// SIGINT/SIGTERM interrupt accept()/recv() (no SA_RESTART), so ros2 launch / Ctrl-C end it with exit 0.
void install_stop_handler() {
  struct sigaction action {};
  action.sa_handler = [](int) { stop_requested = 1; };
  sigemptyset(&action.sa_mask);
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);
}

int listen_on(const std::string & path) {
  const int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  std::strcpy(address.sun_path, path.c_str());
  unlink(path.c_str());
  if (fd < 0 || bind(fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0 || listen(fd, 4) < 0) {
    throw std::runtime_error("cannot listen on " + path + ": " + std::strerror(errno));
  }
  return fd;
}
}  // namespace

int main(int argc, char ** argv) {
  try {
    if (argc < 4 || std::strlen(argv[1]) >= sizeof(sockaddr_un{}.sun_path)) {
      std::cerr << "usage: mcu_sim SOCKET --urs FILE [--speed X] [--loop] [--drop-after N --down-time S]\n";
      return 2;
    }
    const std::string path = argv[1];
    std::string file;
    double speed = 1.0, down_time = 3.0;
    bool loop = false;
    std::size_t drop_after = 0;
    for (int i = 2; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--ros-args") break;  // appended by ros2 launch; nothing to configure there
      if (arg == "--urs" && i + 1 < argc) file = argv[++i];
      else if (arg == "--speed" && i + 1 < argc) speed = std::stod(argv[++i]);
      else if (arg == "--loop") loop = true;
      else if (arg == "--drop-after" && i + 1 < argc) drop_after = std::stoul(argv[++i]);
      else if (arg == "--down-time" && i + 1 < argc) down_time = std::stod(argv[++i]);
      else throw std::invalid_argument("unknown argument " + arg);
    }
    if (file.empty() || speed <= 0.0 || speed > 50.0) throw std::invalid_argument("need --urs FILE and 0 < speed <= 50");
    SimulatedMcu mcu(load_scans(file), speed, loop);
    install_stop_handler();
    std::cout << "mcu_sim: serving " << file << " at x" << speed << (loop ? " (loop)" : "") << " on " << path
              << " (simulated MCU, not sensor data)" << std::endl;
    std::size_t next_drop = drop_after;
    while (!stop_requested) {
      const int listener = listen_on(path);
      bool outage = false;
      while (!outage && !stop_requested) {
        const int fd = accept(listener, nullptr, nullptr);
        if (fd < 0) {
          if (errno == EINTR) continue;
          throw std::runtime_error(std::string("accept: ") + std::strerror(errno));
        }
        msgpack::unpacker unpacker;
        msgpack::object_handle request;
        while (!stop_requested) {
          unpacker.reserve_buffer(256);
          const auto n = recv(fd, unpacker.buffer(), 256, 0);
          if (n < 0 && errno == EINTR) continue;
          if (n <= 0) break;
          unpacker.buffer_consumed(static_cast<std::size_t>(n));
          bool alive = true;
          while (alive && unpacker.next(request)) alive = mcu.handle(fd, request.get());
          if (!alive) break;
          if (drop_after > 0 && mcu.released() >= next_drop) {
            outage = true;
            break;
          }
        }
        close(fd);
      }
      close(listener);
      unlink(path.c_str());
      if (!outage) break;
      std::cout << "mcu_sim: router outage for " << down_time << " s after " << mcu.released() << " scans" << std::endl;
      const auto resume = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(down_time));
      while (!stop_requested && Clock::now() < resume) std::this_thread::sleep_for(std::chrono::milliseconds(20));
      mcu.advance();  // scans made during the outage do not count towards the next one
      next_drop = mcu.released() + drop_after;
    }
    std::cout << "mcu_sim: stopped after " << mcu.released() << " scans" << std::endl;
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "mcu_sim: " << error.what() << '\n';
    return 1;
  }
}
