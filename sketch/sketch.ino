// radar-ros2 MCU 펌웨어 (Arduino UNO Q 안의 STM32 칩, Zephyr 운영체제에서 동작).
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

// 초음파 측정 1회의 결과: 상태(정상/실패 이유)와 반사 신호 길이(마이크로초)
struct EchoResult {
  SampleStatus status;
  uint32_t echo_us;
};

// "정면 기준 각도"(-75~+75)를 서보가 알아듣는 0~180 값으로 바꿔 서보를 움직입니다. (정면 0도 = 서보 90)
void move_servo(int angle_deg) {
  const int command = 90 + (cfg::kReverseServo ? -angle_deg : angle_deg);
  servo.write(command);
  moved_at_ms = millis();
}

// 초음파를 한 번 쏘고 반사 신호 길이를 잽니다. 가장 오래 기다려도 약 21 ms (6 ms + 15 ms)입니다.
// 정밀한 시간 측정을 위해 칩의 하드웨어 카운터를 쓰며, 카운터가 한 바퀴 돌아도 뺄셈 결과는 맞게 나옵니다.
EchoResult read_echo() {
  // 쏘기 전에 반사 신호선이 이미 HIGH면 이전 신호가 안 끝난 것 -> 측정하지 않음
  if (digitalRead(cfg::kEchoPin) != LOW) {
    return {radar::kEchoStuckHigh, 0};
  }
  // 12 마이크로초 동안 TRIG를 HIGH로 만들어 초음파를 발사
  digitalWrite(cfg::kTrigPin, HIGH);
  delayMicroseconds(12);
  digitalWrite(cfg::kTrigPin, LOW);

  // 1단계: 반사 신호가 시작(HIGH)될 때까지 기다림. 6 ms 안에 안 오면 no_echo
  const uint32_t trig_end = k_cycle_get_32();
  uint32_t now;
  do {
    now = k_cycle_get_32();
    if (k_cyc_to_us_floor32(now - trig_end) >= cfg::kEchoRiseTimeoutUs) {
      return {radar::kNoEcho, 0};
    }
  } while (digitalRead(cfg::kEchoPin) == LOW);

  // 2단계: 반사 신호가 끝날(LOW) 때까지 기다림. 15 ms 넘으면 echo_timeout
  const uint32_t rising = now;
  do {
    now = k_cycle_get_32();
    if (k_cyc_to_us_floor32(now - rising) >= cfg::kEchoWidthTimeoutUs) {
      return {radar::kEchoTimeout, k_cyc_to_us_floor32(now - rising)};
    }
  } while (digitalRead(cfg::kEchoPin) == HIGH);

  const uint32_t echo_us = k_cyc_to_us_floor32(now - rising);
  // 거리 계산: 음속 343 m/s, 소리가 갔다 돌아오므로 2로 나눔 -> 거리(mm) = 신호 길이(us) * 343 / 2000 (반올림)
  const uint32_t mm = static_cast<uint32_t>((static_cast<uint64_t>(echo_us) * 343u + 1000u) / 2000u);
  if (mm < static_cast<uint32_t>(cfg::kMinRangeMm)) {
    return {radar::kTooNear, echo_us};
  }
  if (mm > static_cast<uint32_t>(cfg::kMaxRangeMm)) {
    return {radar::kTooFar, echo_us};
  }
  return {radar::kOk, echo_us};
}

// 반사 신호 길이(마이크로초)를 거리(mm)로 바꿉니다. 위와 같은 공식입니다.
int32_t echo_to_mm(uint32_t echo_us) {
  return static_cast<int32_t>((static_cast<uint64_t>(echo_us) * 343u + 1000u) / 2000u);
}

void record_sample(int index, SampleStatus status, uint32_t echo_us, uint32_t sample_ms) {
  const int32_t distance_mm = status == radar::kOk ? echo_to_mm(echo_us) : 0;
  urs_server.add_sample(index, status, distance_mm, sample_ms - scan_first_ping_ms);
}

// 스캔 1회가 끝났음을 기록합니다. 한 번 훑는 데 걸린 시간과 스캔 주기도 함께 저장하고,
// 보드의 radar_node가 RPC(urs_radar_scan / urs_radar_read)로 가져갑니다.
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

// 스캔을 한 걸음씩 진행합니다. loop()에서 계속 불리며, 기다릴 시간이 안 됐으면 바로 돌아갑니다.
// (delay()로 오래 멈추지 않으므로 loop()가 계속 돌고, 보드의 RPC 요청에도 바로 답할 수 있습니다.)
void scan_step(uint32_t now) {
  if (phase == Phase::kServoFault) {
    // No servo: nothing is measured; urs_radar_scan answers servo_fault, which radar_node reports.
    return;
  }

  // 서보가 움직인 뒤 충분히 멈췄는지, 직전 발사 후 85 ms가 지났는지 확인. 아니면 다음에 다시 시도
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

  // 거리를 재고 결과를 이번 스캔에 기록 (보드의 radar_node가 RPC로 가져감)
  const EchoResult echo = read_echo();
  last_ping_ms = now;
  pinged_once = true;
  record_sample(next_index, echo.status, echo.echo_us, now);

  // 아직 칸이 남았으면 다음 각도(kStepDeg)로 이동, 마지막 칸까지 쟀으면 -75도로 돌아가며 스캔 완료 처리
  if (++next_index < cfg::kSampleCount) {
    move_servo(cfg::angle_deg(next_index));
  } else {
    move_servo(cfg::kStartDeg);
    phase = Phase::kReturning;
    finish_scan(millis());
  }
}
}  // namespace

// 전원이 켜지면 한 번 실행: 핀 설정, 서보 연결, Bridge 시작(RPC 등록). 이후 곧바로 스캔이 시작됩니다.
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
  if (servo_ok) {
    Monitor.print("radar-ros2: servo attached, scanning -75..+75 deg / ");
    Monitor.print(cfg::kStepDeg);
    Monitor.println(" deg (URS RPC)");
  } else {
    Monitor.println("radar-ros2: SERVO ATTACH FAILED on D9, urs_radar_scan reports servo_fault");
  }
}

// 계속 반복 실행: 스캔을 한 걸음 진행합니다. 보드의 RPC 요청은 이 반복 사이에 처리됩니다.
void loop() {
  scan_step(millis());
  delay(1);
}
