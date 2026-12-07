#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

// fake_router --urs(PROJECT02 펌웨어 에뮬레이션, 녹화 실측 스캔) -> radar_node -> DDS /scan 을 구독해
// 각 스캔이 녹화값과 같은지(거리, 무효 슬롯 NaN, 순서, 중복 없음)와 scan_info·링크 상태를 확인한다.
//   check_urs_replay REPLAY.txt MIN_SCANS [MIN_INVALID_SLOTS]
namespace {
using sensor_msgs::msg::LaserScan;
using diagnostic_msgs::msg::DiagnosticArray;

struct Expected {
  std::vector<int> status;
  std::vector<int> distance_mm;
};

std::vector<Expected> load(const std::string & path) {
  std::ifstream in(path);
  std::vector<Expected> out;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream f(line);
    long period, sweep, st, mm, off;
    f >> period >> sweep;
    Expected e;
    while (f >> st >> mm >> off) {
      e.status.push_back(static_cast<int>(st));
      e.distance_mm.push_back(static_cast<int>(mm));
    }
    out.push_back(e);
  }
  return out;
}

bool same(const LaserScan & scan, const Expected & e) {
  if (scan.ranges.size() != e.status.size()) return false;
  for (std::size_t i = 0; i < e.status.size(); ++i) {
    if (e.status[i] == 0) {
      if (scan.ranges[i] != e.distance_mm[i] / 1000.0f) return false;  // radar_node: mm / 1000.0f
    } else if (!std::isnan(scan.ranges[i])) {
      return false;
    }
  }
  return true;
}

std::string distance_list(const Expected & e) {
  std::string s;
  for (std::size_t i = 0; i < e.status.size(); ++i) {
    if (i) s += ',';
    if (e.status[i] == 0) s += std::to_string(e.distance_mm[i]);
  }
  return s;
}
}  // namespace

int main(int argc, char ** argv) {
  using namespace std::chrono_literals;
  if (argc < 3) {
    std::cerr << "usage: check_urs_replay REPLAY.txt MIN_SCANS\n";
    return 2;
  }
  const auto expected = load(argv[1]);
  const int min_scans = std::stoi(argv[2]);
  const int min_invalid = argc > 3 ? std::stoi(argv[3]) : 0;
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("urs_replay_check");
    std::vector<std::size_t> matched;
    std::map<std::int64_t, std::size_t> by_stamp;  // stamp -> recorded index
    std::map<std::int64_t, std::string> info_distances;
    std::vector<std::string> links;
    int invalid_slots = 0;
    auto scan_sub = node->create_subscription<LaserScan>("/scan", rclcpp::SensorDataQoS(), [&](const LaserScan & s) {
      if (s.header.frame_id != "radar_link" || s.ranges.size() != 11 ||
          std::abs(s.angle_min - (-75.0f * 3.14159265f / 180.0f)) > 1e-4f ||
          std::abs(s.angle_increment - (15.0f * 3.14159265f / 180.0f)) > 1e-4f) {
        throw std::runtime_error("unexpected LaserScan geometry");
      }
      std::size_t k = expected.size();
      for (std::size_t j = 0; j < expected.size(); ++j) {
        if (same(s, expected[j])) {
          k = j;
          break;
        }
      }
      if (k == expected.size()) throw std::runtime_error("received a scan that is not in the recording");
      if (!matched.empty() && k != matched.back() + 1) {
        throw std::runtime_error("scans out of order, duplicated or skipped: " + std::to_string(matched.back()) +
                                 " -> " + std::to_string(k));
      }
      for (float r : s.ranges) invalid_slots += std::isnan(r) ? 1 : 0;
      matched.push_back(k);
      by_stamp[rclcpp::Time(s.header.stamp).nanoseconds()] = k;
    });
    auto info_sub = node->create_subscription<DiagnosticArray>(
        "/radar/scan_info", rclcpp::QoS(50).reliable(), [&](const DiagnosticArray & a) {
          for (const auto & kv : a.status.at(0).values) {
            if (kv.key == "distance_mm") info_distances[rclcpp::Time(a.header.stamp).nanoseconds()] = kv.value;
          }
        });
    auto link_sub = node->create_subscription<std_msgs::msg::String>(
        "/radar/connection_status", rclcpp::QoS(1).reliable().transient_local(),
        [&](const std_msgs::msg::String & m) { links.push_back(m.data); });

    // Until the last recorded scan has arrived (the fake router does not loop), or the deadline.
    const auto deadline = std::chrono::steady_clock::now() + 40s;
    while ((matched.empty() || matched.back() + 1 < expected.size()) &&
           std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(10ms);
    }
    rclcpp::spin_some(node);
    if (static_cast<int>(matched.size()) < min_scans) {
      throw std::runtime_error("only " + std::to_string(matched.size()) + " scans received");
    }
    int info_checked = 0;
    for (const auto & [stamp, k] : by_stamp) {
      auto it = info_distances.find(stamp);
      if (it == info_distances.end()) continue;
      if (it->second != distance_list(expected[k])) throw std::runtime_error("scan_info distance_mm differs");
      ++info_checked;
    }
    if (info_checked < min_scans - 1) throw std::runtime_error("scan_info not joined by stamp");
    if (links.empty() || links.back() != "CONNECTED") throw std::runtime_error("connection status is not CONNECTED");
    if (invalid_slots < min_invalid) {
      throw std::runtime_error("only " + std::to_string(invalid_slots) + " invalid slots seen");
    }
    std::cout << matched.size() << " recorded scans (" << matched.front() << ".." << matched.back()
              << ") received in order, values identical, " << invalid_slots << " invalid slots as NaN, "
              << info_checked << " scan_info joined, link " << links.back() << '\n';
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAILED: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
