// Per-sample measurement result of the radar-ros2 firmware (MCU-internal).
// Linux only sees valid / invalid: urs_rpc.hpp turns every status other than kOk into an invalid
// URS record (range 0, valid 0), which the board's radar_node publishes as NaN in /scan.
#pragma once

#include <stdint.h>

namespace radar {

// distance_mm is only meaningful for kOk.
enum SampleStatus : int32_t {
  kOk = 0,             // echo received and distance inside [min_range_mm, max_range_mm]
  kNoEcho = 1,         // ECHO never went HIGH after TRIG (sensor not answering: power/wiring)
  kEchoTimeout = 2,    // ECHO went HIGH but did not fall in time (no reflection within range)
  kTooNear = 3,        // echo shorter than min_range_mm
  kTooFar = 4,         // echo returned but beyond max_range_mm
  kEchoStuckHigh = 5,  // ECHO was already HIGH before TRIG (previous echo still pending)
  kServoFault = 6,     // servo could not be attached; no measurement was attempted
};

}  // namespace radar
