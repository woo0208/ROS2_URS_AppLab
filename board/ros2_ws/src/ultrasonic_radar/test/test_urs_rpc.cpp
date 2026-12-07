#include "scan_data.hpp"
#include "urs_rpc.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

// PROJECT02 펌웨어의 URS RPC 호환 계층(sketch/urs_rpc.hpp)을 PROJECT01의 radar::Scan 검증으로
// 확인한다. 즉 PROJECT01 radar_node가 받아들이는 응답인지 PROJECT01 코드가 판정한다.
namespace {
using namespace radar;

void check(bool condition, const char * message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// 녹화된 실측 스캔 한 개(docs/evidence/powered_capture_1.json, scan 969)의 거리(mm)와 offset(ms).
constexpr int kRecordedMm[11] = {1058, 1059, 1042, 775, 751, 759, 764, 765, 768, 507, 508};
constexpr unsigned kRecordedOffset[11] = {0, 86, 171, 257, 343, 429, 514, 600, 686, 772, 858};

void feed(urs::ScanSnapshotServer & server, std::uint32_t first, std::uint32_t done, std::uint32_t period,
          int delta_mm = 0, int invalid_index = -1, std::int32_t invalid_status = 2) {
  for (int i = 0; i < urs::kCount; ++i) {
    const bool invalid = i == invalid_index;
    server.add_sample(i, invalid ? invalid_status : 0, invalid ? 0 : kRecordedMm[i] + delta_mm, kRecordedOffset[i]);
  }
  server.complete_scan(first, done, period);
}

// PROJECT01 radar_node와 같은 순서로 읽는다: 메타데이터 -> 4개씩 청크.
Scan read_like_radar_node(urs::ScanSnapshotServer & server, std::int32_t id, std::uint32_t now) {
  const auto metadata = server.scan_status(id, now);
  check(metadata[status] == ready, "scan not ready");
  Scan scan(metadata, id);  // PROJECT01 metadata validation
  while (!scan.complete()) {
    scan.append(server.read_samples(id, scan.next_index()));  // PROJECT01 record validation
  }
  return scan;
}

void test_probe_and_servo_fault() {
  urs::ScanSnapshotServer server;
  auto probe = server.scan_status(0, 10);
  check(probe[version] == protocol_version && probe[status] == busy && probe[scan_id] == 0,
        "ID 0 is the firmware probe (busy), as radar_node --check-firmware expects");
  check(probe[width_deg] == 150 && probe[step_deg] == 15 && probe[count] == 11, "geometry 150/15/11");
  check(server.read_samples(0, 0)[0] == 0, "probe has no samples");
  server.set_servo_ok(false);
  feed(server, 1000, 1861, 1310);
  check(server.scan_status(5, 3000)[status] == servo_fault, "servo fault reported");
  check(server.read_samples(5, 0)[0] == 0, "no samples on servo fault");
}

void test_request_binding_and_values() {
  urs::ScanSnapshotServer server;
  check(server.scan_status(42, 2000)[status] == pending, "no completed scan yet: pending");
  check(server.read_samples(42, 0)[0] == 0, "nothing to read while pending");
  check(server.scan_status(42, 2100)[status] == pending, "still pending");
  feed(server, 2311, 3172, 1311, 0, 9, 2);                      // slot 9 echo_timeout
  const Scan scan = read_like_radar_node(server, 42, 3300);
  check(scan.first_ms == 2311 && scan.sweep_duration_ms == 861 && scan.scan_period_ms == 1311,
        "timing metadata");
  check(scan.scan_age_ms == 3300 - 2311, "age = now - first ping (radar_node stamps the first ping)");
  const auto ranges = scan.ranges_m();
  for (int i = 0; i < 11; ++i) {
    if (i == 9) {
      check(std::isnan(ranges[i]), "invalid slot -> NaN");
    } else {
      check(ranges[i] == kRecordedMm[i] / 1000.0f, "recorded distance in metres");
    }
    check(scan.samples[i].angle_deg == -75 + 15 * i, "angle of slot i");
  }
  check(std::abs(scan.time_increment() - 0.0858f) < 1e-4f, "time_increment from the offsets");
}

void test_freeze_and_no_duplicates() {
  urs::ScanSnapshotServer server;
  check(server.scan_status(7, 0)[status] == pending, "pending");
  feed(server, 100, 961, 0);
  check(server.scan_status(7, 1000)[status] == ready, "bound to the first completed scan");
  feed(server, 1411, 2272, 1311, 50);  // a newer scan completes while radar_node is reading
  const Scan frozen = read_like_radar_node(server, 7, 2300);
  check(frozen.first_ms == 100 && frozen.samples[0].distance_mm == kRecordedMm[0], "reads stay on the frozen scan");
  check(frozen.scan_period_ms == frozen.sweep_duration_ms, "unknown first period -> sweep (PROJECT01 rule)");
  // radar_node advances the ID after publishing: the scan that completed meanwhile is not lost.
  const Scan second = read_like_radar_node(server, 8, 2310);
  check(second.first_ms == 1411 && second.samples[0].distance_mm == kRecordedMm[0] + 50, "unserved scan delivered");
  check(server.scan_status(9, 2320)[status] == pending, "no duplicate of an already published scan");
  feed(server, 2722, 3583, 1311, 100);
  const Scan next = read_like_radar_node(server, 9, 3600);
  check(next.first_ms == 2722 && next.samples[0].distance_mm == kRecordedMm[0] + 100, "next scan delivered");
  check(server.read_samples(7, 0)[0] == 0, "a stale ID reads count 0 (SnapshotExpired in radar_node)");
  check(server.read_samples(9, 11)[0] == 0 && server.read_samples(9, -1)[0] == 0, "index bounds");
}

void test_incomplete_and_edge_timing() {
  urs::ScanSnapshotServer server;
  check(server.scan_status(3, 0)[status] == pending, "pending");
  for (int i = 0; i < 10; ++i) {
    server.add_sample(i, 0, 900, kRecordedOffset[i]);  // slot 10 never arrives
  }
  server.complete_scan(0, 900, 1300);
  check(server.scan_status(3, 1000)[status] == pending, "a partial scan is never exposed");
  // done - first == last offset (instant echo on the last slot): sweep is raised to stay > offsets.
  feed(server, 2000, 2000 + 858, 1300);
  const Scan s = read_like_radar_node(server, 3, 3000);
  check(s.sweep_duration_ms == 859, "sweep > last offset");
  // millis() wrap-around between the first ping and the request.
  urs::ScanSnapshotServer wrap;
  wrap.scan_status(9, std::numeric_limits<std::uint32_t>::max() - 2000);
  const std::uint32_t first = std::numeric_limits<std::uint32_t>::max() - 500;
  feed(wrap, first, first + 861, 1310);
  const Scan w = read_like_radar_node(wrap, 9, first + 1000);
  check(w.scan_age_ms == 1000, "age across the 32-bit wrap");
}

void test_status_codes_never_give_zero_range() {
  for (std::int32_t code = 1; code <= 6; ++code) {
    urs::ScanSnapshotServer server;
    server.scan_status(11, 0);
    feed(server, 10, 871, 1310, 0, 4, code);
    const Scan s = read_like_radar_node(server, 11, 1000);
    check(!s.samples[4].valid && s.samples[4].distance_mm == 0, "invalid record carries range 0");
    check(std::isnan(s.ranges_m()[4]), "invalid -> NaN, never 0 m");
  }
}
}  // namespace

int main() {
  try {
    test_probe_and_servo_fault();
    test_request_binding_and_values();
    test_freeze_and_no_duplicates();
    test_incomplete_and_edge_timing();
    test_status_codes_never_give_zero_range();
    std::cout << "URS RPC compatibility: 5 test groups passed\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAILED: " << error.what() << '\n';
    return 1;
  }
}
