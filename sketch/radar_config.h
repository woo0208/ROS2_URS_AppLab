// radar-ros2 앱의 핀 번호, 스캔 각도, 시간 설정을 한곳에 모아 둔 파일입니다.
// 핀 배치는 이전 radar-app과 같습니다 (HC-SR04는 D7/D8, SG90 서보는 D9).
// 값을 바꾸고 싶으면 이 파일만 고치면 됩니다.
#pragma once

#include <stdint.h>

namespace radar_config {

// --- 배선 (UNO Q MCU 핀) ---
constexpr int kTrigPin = 7;   // D7 -> HC-SR04 TRIG (초음파 발사 신호)
constexpr int kEchoPin = 8;   // D8 <- HC-SR04 ECHO (반사 신호). 5 V 신호를 저항으로 3.3 V 수준으로 낮춰 연결
constexpr int kServoPin = 9;  // D9 -> SG90 서보 신호선 (하드웨어 PWM)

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

// --- 거리 측정 ---
constexpr int kMinRangeMm = 20;    // 이보다 가까우면 "너무 가까움(too_near)"으로 처리
constexpr int kMaxRangeMm = 2000;  // 이보다 멀면 "너무 멂(too_far)"으로 처리
constexpr uint32_t kEchoRiseTimeoutUs = 6000;    // 발사 후 반사 신호가 시작되기까지 기다리는 최대 시간 (6 ms)
constexpr uint32_t kEchoWidthTimeoutUs = 15000;  // 반사 신호가 끝나기까지 기다리는 최대 시간 (2 m 왕복에 약 11.7 ms 필요)

// --- Timing ---
constexpr uint32_t kSettleMs = 65;         // after a step before pinging (kPingIntervalMs dominates)
constexpr uint32_t kReturnMs = 450;        // after returning from +75 deg to -75 deg
constexpr uint32_t kPingIntervalMs = 85;   // HC-SR04 needs > 60 ms between triggers

// --- 서보 보정 ---
constexpr int kServoMinUs = 1000;  // 서보 최소 펄스 폭 (한쪽 끝)
constexpr int kServoMaxUs = 2000;  // 서보 최대 펄스 폭 (반대쪽 끝)
constexpr bool kReverseServo = false;  // 위에서 봤을 때 +각도가 시계 방향으로 돌면 true로 바꾸세요

// At most 63 samples (urs_rpc.hpp slot mask), so 3 deg is the finest step; finer would add little anyway with
// an SG90 (about 1-2 deg dead band) and a 15-30 deg wide echo beam.
static_assert(150 % kStepDeg == 0, "The 150 deg fan must be a whole number of steps.");
static_assert(kSampleCount >= 2 && kSampleCount <= 63, "Sample count must stay small and bounded.");
static_assert(angle_deg(kSampleCount - 1) <= 90 && kStartDeg >= -90, "Angles must fit the servo travel.");
static_assert(kPingIntervalMs > 60, "Ultrasonic triggers need more than 60 ms spacing.");
static_assert(kServoMinUs < kServoMaxUs, "Servo pulse limits must be ordered.");

}  // namespace radar_config
