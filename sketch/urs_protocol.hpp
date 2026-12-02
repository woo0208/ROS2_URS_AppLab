// URS RPC wire protocol, copied unchanged from PROJECT01 (ROS2_URS
// firmware/radar_app/sketch/radar_protocol.hpp). Shared by the MCU compatibility layer
// (urs_rpc.hpp) and the board-side ROS 2 node (board/ros2_ws/src/ultrasonic_radar), so the
// PROJECT01 radar_node runs against this firmware without protocol changes.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

// MCU와 Linux가 공유하는 스캔 기하, 거리 계산, MessagePack 배열 규격이다.
namespace radar {

constexpr int min_range_mm = 20;
constexpr int max_range_mm = 2000;
constexpr int max_samples = 181;
constexpr int max_scan_id = 0x7fffffff;

struct Geometry {
  int width_deg;
  int step_deg;

  // 중심 0°를 기준으로 시작한다. 마지막 각도는 일정한 간격으로 도달 가능한 값이다.
  constexpr bool valid() const {
    return width_deg >= 2 && width_deg <= 180 && width_deg % 2 == 0 &&
           step_deg >= 1 && step_deg <= width_deg;
  }
  constexpr int start() const { return -width_deg / 2; }
  constexpr int count() const { return valid() ? width_deg / step_deg + 1 : 0; }
  constexpr int angle(int index) const { return start() + index * step_deg; }
};

constexpr Geometry default_geometry{120, 10};

// 소리의 속도 343 m/s를 사용한다. 왕복 시간(µs)에 343/2000을 곱하면 편도 거리(mm)가 된다.
// 0은 타임아웃도 포함하는 무효 거리다. 물리 거리 범위를 검사한 뒤 가장 가까운 mm로 반올림한다.
constexpr int distance_mm(std::uint32_t echo_us) {
  const auto scaled = static_cast<std::uint64_t>(echo_us) * 343;
  return scaled >= min_range_mm * 2000u && scaled <= max_range_mm * 2000u
             ? static_cast<int>((scaled + 1000) / 2000)
             : 0;
}

struct Measurement {
  std::int32_t scan_id;
  int sample_index;
  int angle_deg;
  int distance_mm;
  bool valid;
  std::uint32_t timestamp_ms;  // MCU의 단조 시계, TRIG 직전 시각
};

constexpr const char *scan_method = "urs_radar_scan";
constexpr const char *read_method = "urs_radar_read";
constexpr const char *socket_path = "/var/run/arduino-router.sock";
constexpr std::uint32_t protocol_version = 1;

enum ScanStatus : std::uint32_t { pending, ready, busy, servo_fault };
enum MetadataField : std::size_t {
  version, status, scan_id, width_deg, step_deg, count, first_tick_ms,
  sweep_ms, period_ms, age_ms, metadata_fields
};
using Metadata = std::array<std::uint32_t, metadata_fields>;

// 샘플 4개까지 한 번에 보낸다. 각 정수의 최대 인코딩 길이 5바이트로 계산해도
// RPC 헤더를 포함한 응답은 Bridge의 256바이트 제한 이내다.
constexpr int chunk_capacity = 4;
enum RecordField : std::size_t {
  record_id, sample_index, angle_deg, range_mm, valid_flag, offset_ms, record_fields
};
using Chunk = std::array<std::int32_t, 1 + chunk_capacity * record_fields>;

}  // namespace radar
