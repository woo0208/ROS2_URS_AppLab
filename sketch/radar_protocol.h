// Per-sample measurement result of the radar-ros2 firmware (MCU-internal).
// Linux only sees valid / invalid: urs_rpc.hpp turns every status other than kOk into an invalid
// URS record (range 0, valid 0), which the board's radar_node publishes as NaN in /scan.
#pragma once

#include <stdint.h>

namespace radar {

// distance_mm is only meaningful for kOk.
enum SampleStatus : int32_t {
  kOk = 0,             // 정상: 반사 신호를 받았고 거리도 측정 범위 안
  kNoEcho = 1,         // 발사 후 반사 신호가 아예 시작되지 않음 (센서 무응답: 전원·배선 확인)
  kEchoTimeout = 2,    // 반사 신호가 너무 길게 이어짐 (측정 범위 안에 반사되는 물체 없음)
  kTooNear = 3,        // 최소 거리보다 가까움
  kTooFar = 4,         // 반사는 왔지만 최대 거리보다 멂
  kEchoStuckHigh = 5,  // 발사 전부터 반사 신호선이 HIGH (이전 신호가 아직 안 끝남)
  kServoFault = 6,     // 서보 연결 실패. 측정을 시도하지 않음
};

}  // namespace radar
