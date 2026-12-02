// radar-ros2 MCU 펌웨어 (Arduino UNO Q 안의 STM32 칩, Zephyr 운영체제에서 동작).
//
// 하는 일:
//   1. SG90 서보를 -75도부터 +75도까지 15도씩 돌립니다 (한 바퀴에 11칸).
//   2. 칸마다 HC-SR04 초음파 센서로 거리를 잽니다.
//   3. 잰 값을 한 칸씩 바로 Bridge.notify() 로 Linux에 보냅니다.
// 전원이 켜지면(setup) 바로 스캔을 시작하고, Linux나 네트워크를 절대 기다리지 않습니다.
// 받는 쪽이 없으면 메시지는 그냥 버려질 뿐 스캔은 계속됩니다.

#include <Arduino.h>
#include <Arduino_HardwareServo.h>
#include <Arduino_RouterBridge.h>

#include <array>

#include "radar_config.h"
#include "radar_protocol.h"

namespace {
namespace cfg = radar_config;
using radar::SampleStatus;

// 지금 스캔이 어느 단계인지: 측정 중 / 시작 위치로 돌아가는 중 / 서보 고장
enum class Phase : int32_t { kMeasuring = 0, kReturning = 1, kServoFault = 2 };

HardwareServo servo;
bool servo_ok = false;
Phase phase = Phase::kReturning;
uint32_t scan_id = 1;            // MCU가 매기는 스캔 번호. MCU가 재시작하면 1부터 다시 시작
uint32_t scans_completed = 0;
int next_index = 0;
uint32_t moved_at_ms = 0;
uint32_t last_ping_ms = 0;
bool pinged_once = false;
uint32_t scan_first_ping_ms = 0;
uint32_t prev_scan_first_ping_ms = 0;
uint32_t last_heartbeat_ms = 0;
int32_t last_status = radar::kOk;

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

// 측정 1칸을 Linux로 보냅니다. 실패한 칸은 거리를 0으로 보내지만, 상태 코드가 함께 가므로
// Linux 쪽에서 "거리 없음(null)"으로 바꿔 처리합니다.
void send_sample(int index, SampleStatus status, uint32_t echo_us, uint32_t sample_ms) {
  const int32_t distance_mm = status == radar::kOk ? echo_to_mm(echo_us) : 0;
  last_status = status;
  Bridge.notify(radar::kSampleMethod, static_cast<int32_t>(scan_id), static_cast<int32_t>(index),
                static_cast<int32_t>(cfg::angle_deg(index)), distance_mm, static_cast<int32_t>(status),
                static_cast<int32_t>(echo_us), static_cast<int32_t>(sample_ms - scan_first_ping_ms));
}

// 스캔 1회(11칸)가 끝났음을 알립니다. 한 번 훑는 데 걸린 시간과 스캔 주기도 함께 보냅니다.
void finish_scan(uint32_t now) {
  const int32_t sweep_ms = static_cast<int32_t>(now - scan_first_ping_ms);
  const int32_t period_ms =
      scans_completed > 0 ? static_cast<int32_t>(scan_first_ping_ms - prev_scan_first_ping_ms) : 0;
  Bridge.notify(radar::kScanDoneMethod, static_cast<int32_t>(scan_id),
                static_cast<int32_t>(cfg::kSampleCount), sweep_ms, period_ms);
  prev_scan_first_ping_ms = scan_first_ping_ms;
  ++scans_completed;
  scan_id = scan_id >= 0x7ffffffeu ? 1 : scan_id + 1;
  next_index = 0;
}

// Linux가 시작할 때 한 번 호출합니다. 펌웨어의 각도·핀·시간 설정을 돌려줘서
// Linux가 "MCU와 연결이 잘 됐고 설정이 맞는지" 확인할 수 있게 합니다.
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

// 스캔을 한 걸음씩 진행합니다. loop()에서 계속 불리며, 기다릴 시간이 안 됐으면 바로 돌아갑니다.
// (delay()로 멈춰 기다리지 않기 때문에 그 사이에도 1초 "살아 있음" 신호를 보낼 수 있습니다.)
void scan_step(uint32_t now) {
  if (phase == Phase::kServoFault) {
    // 서보가 없을 때: 측정은 못 하지만 "서보 고장" 스캔을 계속 보내서 PC 화면에 고장이 표시되게 합니다.
    if (now - scan_first_ping_ms >= cfg::kServoFaultScanMs) {
      scan_first_ping_ms = now;
      for (int i = 0; i < cfg::kSampleCount; ++i) {
        send_sample(i, radar::kServoFault, 0, now);
      }
      finish_scan(now);
    }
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

  // 거리를 재고 결과를 바로 Linux로 보냄
  const EchoResult echo = read_echo();
  last_ping_ms = now;
  pinged_once = true;
  send_sample(next_index, echo.status, echo.echo_us, now);

  // 아직 칸이 남았으면 15도 이동, 11칸을 다 쟀으면 -75도로 돌아가며 스캔 완료 알림
  if (++next_index < cfg::kSampleCount) {
    move_servo(cfg::angle_deg(next_index));
  } else {
    move_servo(cfg::kStartDeg);
    phase = Phase::kReturning;
    finish_scan(millis());
  }
}
}  // namespace

// 전원이 켜지면 한 번 실행: 핀 설정, 서보 연결, Bridge 시작. 이후 곧바로 스캔이 시작됩니다.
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

  Bridge.begin();
  Bridge.provide_safe(radar::kGetConfigMethod, get_config);
  Monitor.begin();
  Monitor.println(servo_ok ? "radar-ros2: servo attached, scanning -75..+75 deg / 15 deg"
                           : "radar-ros2: SERVO ATTACH FAILED on D9, sending servo_fault samples");
}

// 계속 반복 실행: 스캔을 한 걸음 진행하고, 1초마다 "살아 있음" 신호를 보냅니다.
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
