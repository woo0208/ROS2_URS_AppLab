// MCU와 Linux가 서로 주고받는 메시지의 "약속"을 정의한 파일입니다.
// Linux 쪽 python/radar_protocol.py 에도 같은 값이 들어 있으니, 한쪽을 바꾸면 반드시 다른 쪽도 같이 바꾸세요.
#pragma once

#include <stdint.h>

namespace radar {

constexpr int32_t kProtocolVersion = 1;  // 약속의 버전 번호. 서로 다르면 Linux가 연결을 거부합니다

// MCU -> Linux 로 보내는 알림 (답장을 기다리지 않고 보내기만 함, 항상 작고 정해진 개수의 값).
//   radar_sample: 측정 1칸 (mcu_scan_id, sample_index, angle_deg, distance_mm, status, echo_us, offset_ms)
//   radar_scan_done: 스캔 1회 끝 (mcu_scan_id, sample_count, sweep_ms, period_ms)
//   radar_heartbeat: 1초마다 "살아 있음" 신호 (uptime_ms, scans_completed, servo_ok, last_status)
constexpr const char *kSampleMethod = "radar_sample";
constexpr const char *kScanDoneMethod = "radar_scan_done";
constexpr const char *kHeartbeatMethod = "radar_heartbeat";

// Linux -> MCU 로 보내는 요청. MCU는 아래 ConfigField 순서대로 설정값 배열을 돌려줍니다.
constexpr const char *kGetConfigMethod = "radar_get_config";

// 측정 1칸의 결과 상태. 거리(distance_mm)는 kOk(정상)일 때만 의미가 있습니다.
enum SampleStatus : int32_t {
  kOk = 0,             // 정상: 반사 신호를 받았고 거리도 측정 범위 안
  kNoEcho = 1,         // 발사 후 반사 신호가 아예 시작되지 않음 (센서 무응답: 전원·배선 확인)
  kEchoTimeout = 2,    // 반사 신호가 너무 길게 이어짐 (측정 범위 안에 반사되는 물체 없음)
  kTooNear = 3,        // 최소 거리보다 가까움
  kTooFar = 4,         // 반사는 왔지만 최대 거리보다 멂
  kEchoStuckHigh = 5,  // 발사 전부터 반사 신호선이 HIGH (이전 신호가 아직 안 끝남)
  kServoFault = 6,     // 서보 연결 실패. 측정을 시도하지 않음
};

// radar_get_config 가 돌려주는 설정값 배열의 순서 (몇 번째 칸에 어떤 값이 있는지)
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
  kConfigFields  // 전체 칸 수 (마지막에 두어 자동으로 개수가 계산됨)
};

}  // namespace radar
