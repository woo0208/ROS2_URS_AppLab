#include "scan_data.hpp"

#include <algorithm>
#include <limits>

namespace radar {

// F07. 메타데이터에서 기하와 시각(ms)을 읽고, 자료형 범위와 프로토콜 버전을 검사한다.
Scan::Scan(const Metadata & metadata, std::int32_t requested_id)
    : id(requested_id),
      geometry{static_cast<int>(metadata[width_deg]), static_cast<int>(metadata[step_deg])},
      first_ms(metadata[first_tick_ms]), sweep_duration_ms(metadata[sweep_ms]),
      scan_period_ms(metadata[period_ms]), scan_age_ms(metadata[age_ms]) {
  if (metadata[version] != protocol_version || metadata[status] != ready ||
      id <= 0 || metadata[scan_id] != static_cast<std::uint32_t>(id) ||
      metadata[width_deg] > 180 || metadata[step_deg] > 180 || !geometry.valid() ||
      metadata[count] != static_cast<std::uint32_t>(geometry.count()) ||
      sweep_duration_ms == 0 || scan_period_ms == 0 || scan_age_ms < sweep_duration_ms) {
    throw std::runtime_error("invalid scan metadata");
  }
  samples.reserve(geometry.count());
}

// F08. 동일 스캔의 연속 슬롯만 추가한다. 순번, 각도, 유효 거리와 시각을 확인한 뒤
// 묶음 전체를 반영하므로 잘못된 묶음 일부가 스캔에 들어가지 않는다.
void Scan::append(const Chunk & chunk) {
  const int next = next_index();
  const int expected = std::min(chunk_capacity, geometry.count() - next);
  if (chunk[0] == 0) {
    throw SnapshotExpired("scan snapshot expired or MCU restarted");
  }
  if (expected == 0 || chunk[0] != expected) {
    throw std::runtime_error("invalid record count");
  }
  std::array<Measurement, chunk_capacity> pending_samples{};
  for (int i = 0; i < expected; ++i) {
    const auto * record = &chunk[1 + i * record_fields];
    const auto offset = static_cast<std::uint32_t>(record[offset_ms]);
    const auto index = next + i;
    const auto previous_offset = i > 0
        ? pending_samples[i - 1].timestamp_ms - first_ms
        : (next > 0 ? samples.back().timestamp_ms - first_ms : 0);
    const bool valid = record[valid_flag] == 1;
    const auto range = record[range_mm];
    if (record[record_id] != id || record[sample_index] != index ||
        record[angle_deg] != geometry.angle(index) || record[valid_flag] < 0 ||
        record[valid_flag] > 1 || (valid ? (range < min_range_mm || range > max_range_mm) : range != 0) ||
        record[offset_ms] < 0 || offset >= sweep_duration_ms ||
        (index == 0 ? offset != 0 : (offset <= previous_offset || offset - previous_offset <= 60))) {
      throw std::runtime_error("invalid or out-of-order measurement");
    }
    pending_samples[i] = {id, index, record[angle_deg], range, valid, first_ms + offset};
  }
  samples.insert(samples.end(), pending_samples.begin(), pending_samples.begin() + expected);
}

int Scan::next_index() const { return static_cast<int>(samples.size()); }
bool Scan::complete() const { return next_index() == geometry.count(); }

// LaserScan은 표본 간격 하나만 저장한다. 첫/마지막 TRIG 시간차를 간격 수로 나눈다.
float Scan::time_increment() const {
  if (!complete()) {
    throw std::logic_error("scan is incomplete");
  }
  const auto elapsed = samples.back().timestamp_ms - first_ms;
  return (elapsed / 1000.0f) / (geometry.count() - 1);
}

// 슬롯마다 mm를 m로 변환한다. 유효하지 않은 거리의 각도 슬롯은 NaN으로 유지한다.
std::vector<float> Scan::ranges_m() const {
  if (!complete()) {
    throw std::logic_error("scan is incomplete");
  }
  std::vector<float> result;
  result.reserve(samples.size());
  for (const auto & sample : samples) {
    result.push_back(sample.valid ? sample.distance_mm / 1000.0f
                                  : std::numeric_limits<float>::quiet_NaN());
  }
  return result;
}

}  // namespace radar
