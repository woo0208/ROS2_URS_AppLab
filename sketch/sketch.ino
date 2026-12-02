// radar-ros2 MCU firmware (STM32 / Zephyr on Arduino UNO Q).
//
// Sweeps an SG90 servo from -75 deg to +75 deg in 15 deg steps (11 samples), pings an
// HC-SR04 at every step and pushes each sample to Linux with Bridge.notify().
// Scanning starts in setup() and never waits for Linux or the network: if nobody listens,
// notifications are simply dropped by the router.
//
// The same scans are also served through PROJECT01's polling RPC (urs_radar_scan /
// urs_radar_read, see urs_rpc.hpp) for the board-side ROS 2 node that publishes /scan over DDS.
// Both paths use different router routes, so the App Lab WebSocket path keeps working.

#include <Arduino.h>
#include <Arduino_HardwareServo.h>
#include <Arduino_RouterBridge.h>

#include <array>

#include "radar_config.h"
#include "radar_protocol.h"
#include "urs_rpc.hpp"

namespace {
namespace cfg = radar_config;
using radar::SampleStatus;

static_assert(urs::kCount == cfg::kSampleCount && urs::kGeometry.start() == cfg::kStartDeg &&
                  urs::kGeometry.step_deg == cfg::kStepDeg,
              "URS RPC geometry must match the scan geometry");
static_assert(radar::min_range_mm == cfg::kMinRangeMm && radar::max_range_mm == cfg::kMaxRangeMm,
              "URS RPC range limits must match the firmware");
urs::ScanSnapshotServer urs_server;

enum class Phase : int32_t { kMeasuring = 0, kReturning = 1, kServoFault = 2 };

HardwareServo servo;
bool servo_ok = false;
Phase phase = Phase::kReturning;
uint32_t scan_id = 1;            // MCU-local, restarts at 1 after an MCU reset
uint32_t scans_completed = 0;
int next_index = 0;
uint32_t moved_at_ms = 0;
uint32_t last_ping_ms = 0;
bool pinged_once = false;
uint32_t scan_first_ping_ms = 0;
uint32_t prev_scan_first_ping_ms = 0;
uint32_t last_heartbeat_ms = 0;
int32_t last_status = radar::kOk;

struct EchoResult {
  SampleStatus status;
  uint32_t echo_us;
};

// Converts degrees around straight-ahead (0) to the servo's 0..180 command.
void move_servo(int angle_deg) {
  const int command = 90 + (cfg::kReverseServo ? -angle_deg : angle_deg);
  servo.write(command);
  moved_at_ms = millis();
}

// Measures one echo. Busy-waits at most kEchoRiseTimeoutUs + kEchoWidthTimeoutUs (~21 ms).
// Uses the hardware cycle counter; unsigned subtraction handles wrap-around.
EchoResult read_echo() {
  if (digitalRead(cfg::kEchoPin) != LOW) {
    return {radar::kEchoStuckHigh, 0};
  }
  digitalWrite(cfg::kTrigPin, HIGH);
  delayMicroseconds(12);
  digitalWrite(cfg::kTrigPin, LOW);

  const uint32_t trig_end = k_cycle_get_32();
  uint32_t now;
  do {
    now = k_cycle_get_32();
    if (k_cyc_to_us_floor32(now - trig_end) >= cfg::kEchoRiseTimeoutUs) {
      return {radar::kNoEcho, 0};
    }
  } while (digitalRead(cfg::kEchoPin) == LOW);

  const uint32_t rising = now;
  do {
    now = k_cycle_get_32();
    if (k_cyc_to_us_floor32(now - rising) >= cfg::kEchoWidthTimeoutUs) {
      return {radar::kEchoTimeout, k_cyc_to_us_floor32(now - rising)};
    }
  } while (digitalRead(cfg::kEchoPin) == HIGH);

  const uint32_t echo_us = k_cyc_to_us_floor32(now - rising);
  // Speed of sound 343 m/s: one-way mm = echo_us * 343 / 2000, rounded.
  const uint32_t mm = static_cast<uint32_t>((static_cast<uint64_t>(echo_us) * 343u + 1000u) / 2000u);
  if (mm < static_cast<uint32_t>(cfg::kMinRangeMm)) {
    return {radar::kTooNear, echo_us};
  }
  if (mm > static_cast<uint32_t>(cfg::kMaxRangeMm)) {
    return {radar::kTooFar, echo_us};
  }
  return {radar::kOk, echo_us};
}

int32_t echo_to_mm(uint32_t echo_us) {
  return static_cast<int32_t>((static_cast<uint64_t>(echo_us) * 343u + 1000u) / 2000u);
}

void send_sample(int index, SampleStatus status, uint32_t echo_us, uint32_t sample_ms) {
  const int32_t distance_mm = status == radar::kOk ? echo_to_mm(echo_us) : 0;
  last_status = status;
  Bridge.notify(radar::kSampleMethod, static_cast<int32_t>(scan_id), static_cast<int32_t>(index),
                static_cast<int32_t>(cfg::angle_deg(index)), distance_mm, static_cast<int32_t>(status),
                static_cast<int32_t>(echo_us), static_cast<int32_t>(sample_ms - scan_first_ping_ms));
  urs_server.add_sample(index, status, distance_mm, sample_ms - scan_first_ping_ms);
}

void finish_scan(uint32_t now) {
  const int32_t sweep_ms = static_cast<int32_t>(now - scan_first_ping_ms);
  const int32_t period_ms =
      scans_completed > 0 ? static_cast<int32_t>(scan_first_ping_ms - prev_scan_first_ping_ms) : 0;
  Bridge.notify(radar::kScanDoneMethod, static_cast<int32_t>(scan_id),
                static_cast<int32_t>(cfg::kSampleCount), sweep_ms, period_ms);
  urs_server.complete_scan(scan_first_ping_ms, now, static_cast<uint32_t>(period_ms));
  prev_scan_first_ping_ms = scan_first_ping_ms;
  ++scans_completed;
  scan_id = scan_id >= 0x7ffffffeu ? 1 : scan_id + 1;
  next_index = 0;
}

// Linux asks for the firmware geometry once at startup to verify the Bridge link.
std::array<int32_t, radar::kConfigFields> get_config() {
  std::array<int32_t, radar::kConfigFields> c{};
  c[radar::kCfgProtocolVersion] = radar::kProtocolVersion;
  c[radar::kCfgStartDeg] = cfg::kStartDeg;
  c[radar::kCfgStepDeg] = cfg::kStepDeg;
  c[radar::kCfgCount] = cfg::kSampleCount;
  c[radar::kCfgMinRangeMm] = cfg::kMinRangeMm;
  c[radar::kCfgMaxRangeMm] = cfg::kMaxRangeMm;
  c[radar::kCfgSettleMs] = cfg::kSettleMs;
  c[radar::kCfgReturnMs] = cfg::kReturnMs;
  c[radar::kCfgPingIntervalMs] = cfg::kPingIntervalMs;
  c[radar::kCfgEchoRiseTimeoutUs] = cfg::kEchoRiseTimeoutUs;
  c[radar::kCfgEchoWidthTimeoutUs] = cfg::kEchoWidthTimeoutUs;
  c[radar::kCfgServoOk] = servo_ok ? 1 : 0;
  c[radar::kCfgTrigPin] = cfg::kTrigPin;
  c[radar::kCfgEchoPin] = cfg::kEchoPin;
  c[radar::kCfgServoPin] = cfg::kServoPin;
  c[radar::kCfgUptimeMs] = static_cast<int32_t>(millis());
  c[radar::kCfgScansCompleted] = static_cast<int32_t>(scans_completed);
  return c;
}

// PROJECT01 polling RPC for the board-side ROS 2 node (runs in the main loop: provide_safe).
radar::Metadata urs_scan_status(int32_t id) { return urs_server.scan_status(id, millis()); }
radar::Chunk urs_read_samples(int32_t id, int32_t first) { return urs_server.read_samples(id, first); }

void scan_step(uint32_t now) {
  if (phase == Phase::kServoFault) {
    // No servo: keep the data path alive with explicit fault samples so Linux can report it.
    if (now - scan_first_ping_ms >= cfg::kServoFaultScanMs) {
      scan_first_ping_ms = now;
      for (int i = 0; i < cfg::kSampleCount; ++i) {
        send_sample(i, radar::kServoFault, 0, now);
      }
      finish_scan(now);
    }
    return;
  }

  const uint32_t settle = phase == Phase::kReturning ? cfg::kReturnMs : cfg::kSettleMs;
  if (now - moved_at_ms < settle) return;
  if (pinged_once && now - last_ping_ms < cfg::kPingIntervalMs) return;

  if (phase == Phase::kReturning) {
    phase = Phase::kMeasuring;
    next_index = 0;
  }
  if (next_index == 0) {
    scan_first_ping_ms = now;
  }

  const EchoResult echo = read_echo();
  last_ping_ms = now;
  pinged_once = true;
  send_sample(next_index, echo.status, echo.echo_us, now);

  if (++next_index < cfg::kSampleCount) {
    move_servo(cfg::angle_deg(next_index));
  } else {
    move_servo(cfg::kStartDeg);
    phase = Phase::kReturning;
    finish_scan(millis());
  }
}
}  // namespace

void setup() {
  pinMode(cfg::kTrigPin, OUTPUT);
  digitalWrite(cfg::kTrigPin, LOW);
  pinMode(cfg::kEchoPin, INPUT);

  servo.attach(cfg::kServoPin, cfg::kServoMinUs, cfg::kServoMaxUs);
  servo_ok = servo.attached();
  if (servo_ok) {
    move_servo(cfg::kStartDeg);
    phase = Phase::kReturning;
  } else {
    phase = Phase::kServoFault;
  }

  urs_server.set_servo_ok(servo_ok);
  Bridge.begin();
  Bridge.provide_safe(radar::kGetConfigMethod, get_config);
  Bridge.provide_safe(radar::scan_method, urs_scan_status);
  Bridge.provide_safe(radar::read_method, urs_read_samples);
  Monitor.begin();
  Monitor.println(servo_ok ? "radar-ros2: servo attached, scanning -75..+75 deg / 15 deg"
                           : "radar-ros2: SERVO ATTACH FAILED on D9, sending servo_fault samples");
}

void loop() {
  const uint32_t now = millis();
  scan_step(now);
  if (now - last_heartbeat_ms >= cfg::kHeartbeatMs) {
    last_heartbeat_ms = now;
    Bridge.notify(radar::kHeartbeatMethod, static_cast<int32_t>(now), static_cast<int32_t>(scans_completed),
                  static_cast<int32_t>(servo_ok ? 1 : 0), last_status);
  }
  delay(1);
}
