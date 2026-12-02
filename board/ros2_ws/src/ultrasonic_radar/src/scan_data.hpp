#pragma once

#include "urs_protocol.hpp"  // PROJECT01 radar_protocol.hpp, kept in sketch/

#include <stdexcept>
#include <vector>

// ROS와 독립된 스캔 검증 및 단위 변환을 제공한다.
namespace radar {

struct SnapshotExpired : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct Scan {
  explicit Scan(const Metadata & metadata, std::int32_t requested_id);
  void append(const Chunk & chunk);
  int next_index() const;
  bool complete() const;
  float time_increment() const;
  std::vector<float> ranges_m() const;

  const std::int32_t id;
  const Geometry geometry;
  const std::uint32_t first_ms;
  const std::uint32_t sweep_duration_ms;
  const std::uint32_t scan_period_ms;
  const std::uint32_t scan_age_ms;
  std::vector<Measurement> samples;
};

constexpr float radians(int degrees) {
  return degrees * (3.14159265358979323846f / 180.0f);
}

}  // namespace radar
