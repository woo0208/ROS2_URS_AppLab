#include "mock_scan.hpp"
#include "scan_data.hpp"

#include <cmath>
#include <iostream>
#include <limits>

namespace {
using namespace radar;

void check(bool condition, const char * message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

template<class Exception = std::runtime_error, class Function>
void rejects(Function function, const char * message) {
  try {
    function();
  } catch (const Exception &) {
    return;
  }
  throw std::runtime_error(message);
}

void test_geometry_and_distance() {
  check(default_geometry.count() == 13, "default count");
  for (int i = 0; i < 13; ++i) {
    check(default_geometry.angle(i) == -60 + 10 * i, "default angle");
  }
  check(Geometry{120, 5}.count() == 25 && Geometry{120, 15}.count() == 9 &&
        Geometry{120, 20}.count() == 7, "120 degree variants");
  check(Geometry{150, 15}.count() == 11 && Geometry{180, 20}.count() == 10 &&
        Geometry{180, 1}.count() == max_samples, "150/180 degree variants");
  const Geometry truncated{150, 20};
  check(truncated.count() == 8 && truncated.angle(7) == 65, "non-divisible endpoint");
  check(Geometry{120, 0}.count() == 0 && Geometry{181, 10}.count() == 0 &&
        Geometry{120, 121}.count() == 0, "invalid geometry");
  check(distance_mm(0) == 0 && distance_mm(116) == 0 && distance_mm(117) == 20,
        "timeout and minimum distance");
  check(distance_mm(2915) == 500, "500 mm round trip");
  check(distance_mm(11661) == 2000 && distance_mm(11662) == 0,
        "maximum distance");
  check(distance_mm(std::numeric_limits<std::uint32_t>::max()) == 0, "overflow guard");
}

void test_assembly() {
  constexpr int id = 42;
  constexpr auto first = std::numeric_limits<std::uint32_t>::max() - 500;
  auto metadata = mock_metadata(id, first);
  Scan scan(metadata, id);
  rejects<std::logic_error>([&] { scan.ranges_m(); }, "incomplete scan");
  auto wrong_count = metadata;
  --wrong_count[count];
  rejects([&] { Scan invalid(wrong_count, id); }, "inconsistent sample count");
  auto wrong_version = metadata;
  ++wrong_version[version];
  rejects([&] { Scan invalid(wrong_version, id); }, "inconsistent protocol version");
  auto corrupted = mock_chunk(id, 0);
  ++corrupted[1 + record_fields + sample_index];
  rejects([&] { scan.append(corrupted); }, "wrong sample index");
  check(scan.next_index() == 0, "chunk validation is atomic");
  corrupted = mock_chunk(id, 0);
  corrupted[1 + record_fields + range_mm] = 123;
  rejects([&] { scan.append(corrupted); }, "invalid sample with distance");
  corrupted = mock_chunk(id, 0);
  corrupted[1 + record_fields + offset_ms] = 60;
  rejects([&] { scan.append(corrupted); }, "echo interval must exceed 60ms");
  rejects<SnapshotExpired>([&] { scan.append({}); }, "unavailable snapshot");
  rejects([&] { scan.append(mock_chunk(id + 1, 0)); }, "mixed scan IDs");
  rejects([&] { scan.append(mock_chunk(id, 4)); }, "missing slots");
  scan.append(mock_chunk(id, 0));
  rejects([&] { scan.append(mock_chunk(id, 0)); }, "duplicate slots");
  while (!scan.complete()) {
    scan.append(mock_chunk(id, scan.next_index()));
  }
  const auto distances = scan.ranges_m();
  check(distances.size() == 13 && distances[6] == 0.5f, "range slots and mm to m");
  check(std::isnan(distances[1]) && std::isnan(distances[11]), "NaN slots");
  check(scan.samples[6].timestamp_ms < first, "timestamp rollover");
  check(std::abs(scan.time_increment() - 0.085f) < 0.00001f, "measured time increment");
}
}  // namespace

int main() {
  try {
    test_geometry_and_distance();
    test_assembly();
    std::cout << "geometry, distance, validity and scan assembly passed\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
