// PROJECT01 "URS RPC" served by the PROJECT02 firmware (its only data route to Linux).
//
// PROJECT01's MCU started one scan per new request ID. This firmware scans on its own, so a
// new ID is bound to the newest completed scan that has not been served yet (or waits for the
// next one), and that scan is frozen until the next ID arrives. The board-side radar_node thus
// never gets a scan twice, does not miss scans while it keeps up with the ~1.3 s period, and
// later scans cannot change the samples it is reading. The stamp stays exact because radar_node
// derives it from age_ms. Wire format: urs_protocol.hpp.
//
// Pure C++ (no Arduino headers): the sketch feeds it from its main loop and the RPC handlers
// call it from the same loop (Bridge.provide_safe), and the PC unit tests use it unchanged.
#pragma once

#include <array>
#include <cstdint>

#include "urs_protocol.hpp"

namespace urs {

// The radar's fan: -75 deg .. +75 deg (PROJECT01 Geometry{width, step}). The step comes from
// RADAR_STEP_DEG: the sketch sets it in radar_config.h (included first); PC builds without it (mcu_sim,
// tests) get the 15 deg monitoring scan, and mcu_sim_survey is built with RADAR_STEP_DEG=3.
#ifndef RADAR_STEP_DEG
#define RADAR_STEP_DEG 15
#endif
constexpr radar::Geometry kGeometry{150, RADAR_STEP_DEG};
static_assert(kGeometry.valid() && 150 % RADAR_STEP_DEG == 0, "150 deg must be a whole number of steps");
constexpr int kCount = kGeometry.count();

class ScanSnapshotServer {
public:
  void set_servo_ok(bool ok) { servo_ok_ = ok; }

  // One measured slot of the scan in progress. status 0 = valid; distance_mm is ignored otherwise.
  void add_sample(int index, std::int32_t status, std::int32_t distance_mm, std::uint32_t offset_ms) {
    if (index < 0 || index >= kCount) return;
    if (index == 0) building_mask_ = 0;  // a new sweep starts at index 0
    building_[index] = {status == 0 && distance_mm >= radar::min_range_mm && distance_mm <= radar::max_range_mm,
                        status == 0 ? distance_mm : 0, offset_ms};
    building_mask_ |= std::uint64_t{1} << index;
  }

  // Called when the sweep is finished. period_ms is 0 when unknown (first scan after reset).
  void complete_scan(std::uint32_t first_ping_ms, std::uint32_t done_ms, std::uint32_t period_ms) {
    if (building_mask_ != kFullMask) return;  // never expose a partial scan
    Snapshot s;
    s.samples = building_;
    s.first_ping_ms = first_ping_ms;
    const std::uint32_t last_offset = building_[kCount - 1].offset_ms;
    // PROJECT01 requires every offset < sweep: the sweep ends after the last echo.
    s.sweep_ms = done_ms - first_ping_ms > last_offset ? done_ms - first_ping_ms : last_offset + 1;
    s.period_ms = period_ms > 0 ? period_ms : s.sweep_ms;  // as PROJECT01 did for its first scan
    latest_ = s;
    ++completed_;
    building_mask_ = 0;
  }

  // urs_radar_scan(id): ID 0 is the firmware probe (always "busy", never starts anything).
  radar::Metadata scan_status(std::int32_t id, std::uint32_t now_ms) {
    radar::Metadata m{radar::protocol_version, radar::pending, static_cast<std::uint32_t>(id),
                      static_cast<std::uint32_t>(kGeometry.width_deg),
                      static_cast<std::uint32_t>(kGeometry.step_deg), static_cast<std::uint32_t>(kCount)};
    if (!servo_ok_) {
      m[radar::status] = radar::servo_fault;
      return m;
    }
    if (id <= 0) {
      m[radar::status] = radar::busy;
      return m;
    }
    if (id != request_id_) {  // a new request releases the previous snapshot
      request_id_ = id;
      served_valid_ = false;
    }
    if (!served_valid_ && completed_ != served_seq_) {  // a completed scan not served yet
      served_ = latest_;
      served_seq_ = completed_;
      served_valid_ = true;
    }
    if (served_valid_) {
      m[radar::status] = radar::ready;
      m[radar::first_tick_ms] = served_.first_ping_ms;
      m[radar::sweep_ms] = served_.sweep_ms;
      m[radar::period_ms] = served_.period_ms;
      m[radar::age_ms] = now_ms - served_.first_ping_ms;
    }
    return m;
  }

  // urs_radar_read(id, first): up to 4 records of the frozen scan; count 0 if the ID is stale.
  radar::Chunk read_samples(std::int32_t id, std::int32_t first) const {
    radar::Chunk c{};
    if (!servo_ok_ || !served_valid_ || id != request_id_ || first < 0 || first >= kCount) return c;
    for (int i = first; i < kCount && i < first + radar::chunk_capacity; ++i) {
      const Sample &s = served_.samples[i];
      const int base = 1 + c[0] * radar::record_fields;
      c[base + radar::record_id] = id;
      c[base + radar::sample_index] = i;
      c[base + radar::angle_deg] = kGeometry.angle(i);
      c[base + radar::range_mm] = s.valid ? s.distance_mm : 0;
      c[base + radar::valid_flag] = s.valid ? 1 : 0;
      c[base + radar::offset_ms] = static_cast<std::int32_t>(s.offset_ms);
      ++c[0];
    }
    return c;
  }

private:
  struct Sample {
    bool valid = false;
    std::int32_t distance_mm = 0;
    std::uint32_t offset_ms = 0;
  };
  struct Snapshot {
    std::array<Sample, kCount> samples{};
    std::uint32_t first_ping_ms = 0;
    std::uint32_t sweep_ms = 0;
    std::uint32_t period_ms = 0;
  };
  // One bit per slot: 64 bits cover the survey scan (3 deg = 51 slots); 2 deg (76) would need more.
  static_assert(kCount > 0 && kCount <= 63, "the slot mask must fit in 64 bits");
  static constexpr std::uint64_t kFullMask = (std::uint64_t{1} << kCount) - 1u;

  bool servo_ok_ = true;
  std::array<Sample, kCount> building_{};
  std::uint64_t building_mask_ = 0;
  Snapshot latest_{};
  std::uint32_t completed_ = 0;   // number of completed scans (wraps harmlessly)
  std::uint32_t served_seq_ = 0;  // completed_ value of the last served scan
  std::int32_t request_id_ = 0;
  Snapshot served_{};
  bool served_valid_ = false;
};

}  // namespace urs
