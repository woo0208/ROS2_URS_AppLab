#pragma once

#include "urs_protocol.hpp"  // PROJECT01 radar_protocol.hpp, kept in sketch/

#include <algorithm>

// 하드웨어가 없을 때도 같은 메타데이터와 레코드 검증 경로를 실행하는 입력이다.
namespace radar {

constexpr int mock_period_ms = 1500;
constexpr int mock_interval_ms = 85;
constexpr int mock_sweep_ms = (default_geometry.count() - 1) * mock_interval_ms + 450;

inline Metadata mock_metadata(int id, std::uint32_t first_ms) {
  return {protocol_version, ready, static_cast<std::uint32_t>(id), default_geometry.width_deg,
          default_geometry.step_deg, default_geometry.count(), first_ms, mock_sweep_ms,
          mock_period_ms, mock_sweep_ms};
}

// first부터 최대 4개를 만들며, 가운데 장애물과 두 개의 무효 슬롯을 포함한다.
inline Chunk mock_chunk(int id, int first) {
  Chunk chunk{};
  if (first < 0 || first >= default_geometry.count()) {
    return chunk;
  }
  chunk[0] = std::min(chunk_capacity, default_geometry.count() - first);
  for (int i = 0; i < chunk[0]; ++i) {
    const int index = first + i;
    const bool valid = index != 1 && index != 11;
    const int angle = default_geometry.angle(index);
    const auto base = 1 + i * record_fields;
    chunk[base + record_id] = id;
    chunk[base + sample_index] = index;
    chunk[base + angle_deg] = angle;
    chunk[base + range_mm] = valid ? (angle == 0 ? 500 : 1150 + index * 30) : 0;
    chunk[base + valid_flag] = valid ? 1 : 0;
    chunk[base + offset_ms] = index * mock_interval_ms;
  }
  return chunk;
}

}  // namespace radar
