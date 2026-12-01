// Shared MCU <-> Linux contract for the radar-ros2 App.
// The Python side mirrors these values in python/radar_protocol.py; keep both in sync.
#pragma once

#include <stdint.h>

namespace radar {

constexpr int32_t kProtocolVersion = 1;

// MCU -> Linux notifications (fire-and-forget, fixed small argument lists).
//   radar_sample(mcu_scan_id, sample_index, angle_deg, distance_mm, status, echo_us, offset_ms)
//   radar_scan_done(mcu_scan_id, sample_count, sweep_ms, period_ms)
//   radar_heartbeat(uptime_ms, scans_completed, servo_ok, last_status)
constexpr const char *kSampleMethod = "radar_sample";
constexpr const char *kScanDoneMethod = "radar_scan_done";
constexpr const char *kHeartbeatMethod = "radar_heartbeat";

// Linux -> MCU call. Returns a ConfigArray (see ConfigField).
constexpr const char *kGetConfigMethod = "radar_get_config";

// Per-sample result. distance_mm is only meaningful for kOk.
enum SampleStatus : int32_t {
  kOk = 0,             // echo received and distance inside [min_range_mm, max_range_mm]
  kNoEcho = 1,         // ECHO never went HIGH after TRIG (sensor not answering: power/wiring)
  kEchoTimeout = 2,    // ECHO went HIGH but did not fall in time (no reflection within range)
  kTooNear = 3,        // echo shorter than min_range_mm
  kTooFar = 4,         // echo returned but beyond max_range_mm
  kEchoStuckHigh = 5,  // ECHO was already HIGH before TRIG (previous echo still pending)
  kServoFault = 6,     // servo could not be attached; no measurement was attempted
};

enum ConfigField : int {
  kCfgProtocolVersion = 0,
  kCfgStartDeg,
  kCfgStepDeg,
  kCfgCount,
  kCfgMinRangeMm,
  kCfgMaxRangeMm,
  kCfgSettleMs,
  kCfgReturnMs,
  kCfgPingIntervalMs,
  kCfgEchoRiseTimeoutUs,
  kCfgEchoWidthTimeoutUs,
  kCfgServoOk,
  kCfgTrigPin,
  kCfgEchoPin,
  kCfgServoPin,
  kCfgUptimeMs,
  kCfgScansCompleted,
  kConfigFields
};

}  // namespace radar
