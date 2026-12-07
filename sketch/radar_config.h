// Pin map, scan geometry and timing for the radar-ros2 App.
// Pins match the original radar-app wiring (HC-SR04 on D7/D8, SG90 on D9).
#pragma once

#include <stdint.h>

namespace radar_config {

// --- Wiring (UNO Q MCU header) ---
constexpr int kTrigPin = 7;   // D7 -> HC-SR04 TRIG
constexpr int kEchoPin = 8;   // D8 <- HC-SR04 ECHO through a 5 V -> 3.3 V divider
constexpr int kServoPin = 9;  // D9 -> SG90 signal (hardware PWM)

// --- Scan geometry: -75 deg .. +75 deg, 0 deg = straight ahead ---
// 15 deg = 11 samples, ~1.3 s per sweep: monitoring (default).
// 3 deg = 51 samples, ~4.7 s per sweep: survey mode, a 2D picture of a still scene (docs/SURVEY_EXPERIMENT.md;
// on the PC: scripts/run_pc.sh --survey). Any step that divides 150 works; urs_rpc.hpp takes the same value.
#ifndef RADAR_STEP_DEG
#define RADAR_STEP_DEG 15
#endif
constexpr int kStartDeg = -75;
constexpr int kStepDeg = RADAR_STEP_DEG;
constexpr int kSampleCount = 150 / kStepDeg + 1;
constexpr int angle_deg(int index) { return kStartDeg + index * kStepDeg; }

// --- Ranging ---
constexpr int kMinRangeMm = 20;
constexpr int kMaxRangeMm = 2000;
constexpr uint32_t kEchoRiseTimeoutUs = 6000;    // TRIG -> ECHO rising edge
constexpr uint32_t kEchoWidthTimeoutUs = 15000;  // ECHO HIGH width (2000 mm needs ~11.7 ms)

// --- Timing ---
constexpr uint32_t kSettleMs = 65;         // after a step before pinging (kPingIntervalMs dominates)
constexpr uint32_t kReturnMs = 450;        // after returning from +75 deg to -75 deg
constexpr uint32_t kPingIntervalMs = 85;   // HC-SR04 needs > 60 ms between triggers

// --- Servo calibration ---
constexpr int kServoMinUs = 1000;
constexpr int kServoMaxUs = 2000;
constexpr bool kReverseServo = false;  // set true if +angle turns clockwise seen from above

// At most 63 samples (urs_rpc.hpp slot mask), so 3 deg is the finest step; finer would add little anyway with
// an SG90 (about 1-2 deg dead band) and a 15-30 deg wide echo beam.
static_assert(150 % kStepDeg == 0, "The 150 deg fan must be a whole number of steps.");
static_assert(kSampleCount >= 2 && kSampleCount <= 63, "Sample count must stay small and bounded.");
static_assert(angle_deg(kSampleCount - 1) <= 90 && kStartDeg >= -90, "Angles must fit the servo travel.");
static_assert(kPingIntervalMs > 60, "Ultrasonic triggers need more than 60 ms spacing.");
static_assert(kServoMinUs < kServoMaxUs, "Servo pulse limits must be ordered.");

}  // namespace radar_config
