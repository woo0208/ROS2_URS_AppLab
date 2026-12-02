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

// --- 스캔 각도: -75도부터 +75도까지 15도 간격 = 11칸. 0도 = 정면 ---
constexpr int kStartDeg = -75;
constexpr int kStepDeg = 15;
constexpr int kSampleCount = 11;
// index번째 칸의 각도를 계산합니다. 예) 0번 = -75도, 5번 = 0도, 10번 = +75도
constexpr int angle_deg(int index) { return kStartDeg + index * kStepDeg; }

// --- 거리 측정 ---
constexpr int kMinRangeMm = 20;    // 이보다 가까우면 "너무 가까움(too_near)"으로 처리
constexpr int kMaxRangeMm = 2000;  // 이보다 멀면 "너무 멂(too_far)"으로 처리
constexpr uint32_t kEchoRiseTimeoutUs = 6000;    // 발사 후 반사 신호가 시작되기까지 기다리는 최대 시간 (6 ms)
constexpr uint32_t kEchoWidthTimeoutUs = 15000;  // 반사 신호가 끝나기까지 기다리는 최대 시간 (2 m 왕복에 약 11.7 ms 필요)

// --- 시간 설정 ---
constexpr uint32_t kSettleMs = 65;         // 15도 이동 후 서보 흔들림이 멈추길 기다리는 시간
constexpr uint32_t kReturnMs = 450;        // +75도에서 -75도로 크게 되돌아온 뒤 기다리는 시간
constexpr uint32_t kPingIntervalMs = 85;   // 초음파 발사 간격. HC-SR04는 메아리 간섭을 피하려면 60 ms 이상 필요
constexpr uint32_t kHeartbeatMs = 1000;    // "MCU가 살아 있음" 신호를 보내는 주기 (1초)
constexpr uint32_t kServoFaultScanMs = 1400;  // 서보가 고장일 때 "서보 고장" 스캔을 보내는 주기

// --- 서보 보정 ---
constexpr int kServoMinUs = 1000;  // 서보 최소 펄스 폭 (한쪽 끝)
constexpr int kServoMaxUs = 2000;  // 서보 최대 펄스 폭 (반대쪽 끝)
constexpr bool kReverseServo = false;  // 위에서 봤을 때 +각도가 시계 방향으로 돌면 true로 바꾸세요

// 잘못된 설정값은 컴파일할 때 바로 오류로 막습니다 (보드에 올리기 전에 실수를 발견하기 위함).
static_assert(kSampleCount >= 2 && kSampleCount <= 32, "Sample count must stay small and bounded.");
static_assert(angle_deg(kSampleCount - 1) <= 90 && kStartDeg >= -90, "Angles must fit the servo travel.");
static_assert(kPingIntervalMs > 60, "Ultrasonic triggers need more than 60 ms spacing.");
static_assert(kServoMinUs < kServoMaxUs, "Servo pulse limits must be ordered.");

}  // namespace radar_config
