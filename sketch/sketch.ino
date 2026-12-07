// radar-ros2 MCU firmware (STM32 / Zephyr on Arduino UNO Q).
//
// Sweeps an SG90 servo from -75 deg to +75 deg in RADAR_STEP_DEG steps (radar_config.h: 15 deg =
// 11 samples for monitoring, 3 deg = 51 samples for survey mode) and pings an
// HC-SR04 at every step. Scanning starts in setup() and never waits for Linux or the network.
//
// Completed scans are served through PROJECT01's polling RPC (urs_radar_scan / urs_radar_read,
// see urs_rpc.hpp). The board-side ROS 2 node (board/) reads them over the Arduino Router and
// publishes /scan over Wi-Fi/DDS. Nothing is pushed: if nobody polls, scans are just replaced.

#include <Arduino.h>
#include <Arduino_HardwareServo.h>
#include <Arduino_RouterBridge.h>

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
uint32_t scans_completed = 0;
int next_index = 0;
uint32_t moved_at_ms = 0;
uint32_t last_ping_ms = 0;
bool pinged_once = false;
uint32_t scan_first_ping_ms = 0;
uint32_t prev_scan_first_ping_ms = 0;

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

void record_sample(int index, SampleStatus status, uint32_t echo_us, uint32_t sample_ms) {
  const int32_t distance_mm = status == radar::kOk ? echo_to_mm(echo_us) : 0;
  urs_server.add_sample(index, status, distance_mm, sample_ms - scan_first_ping_ms);
}

void finish_scan(uint32_t now) {
  const uint32_t period_ms = scans_completed > 0 ? scan_first_ping_ms - prev_scan_first_ping_ms : 0;
  urs_server.complete_scan(scan_first_ping_ms, now, period_ms);
  prev_scan_first_ping_ms = scan_first_ping_ms;
  ++scans_completed;
  next_index = 0;
}

// PROJECT01 polling RPC for the board-side ROS 2 node (runs in the main loop: provide_safe).
radar::Metadata urs_scan_status(int32_t id) { return urs_server.scan_status(id, millis()); }
radar::Chunk urs_read_samples(int32_t id, int32_t first) { return urs_server.read_samples(id, first); }

void scan_step(uint32_t now) {
  if (phase == Phase::kServoFault) {
    // No servo: nothing is measured; urs_radar_scan answers servo_fault, which radar_node reports.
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
  record_sample(next_index, echo.status, echo.echo_us, now);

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
  Bridge.provide_safe(radar::scan_method, urs_scan_status);
  Bridge.provide_safe(radar::read_method, urs_read_samples);
  Monitor.begin();
  Monitor.println(servo_ok ? "radar-ros2: servo attached, scanning -75..+75 deg / 15 deg (URS RPC)"
                           : "radar-ros2: SERVO ATTACH FAILED on D9, urs_radar_scan reports servo_fault");
}

void loop() {
  scan_step(millis());
  delay(1);
}
