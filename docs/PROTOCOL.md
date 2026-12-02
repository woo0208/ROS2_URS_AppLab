# radar-ros2 protocols

Two links: **MCU ↔ Linux** (Arduino Router Bridge, MessagePack RPC over the internal UART) and
**Linux → PC** (WebSocket, JSON text frames, schema `radar-ros2.scan` version 1).

## 1. Bridge (MCU ↔ Linux)

Defined in `sketch/radar_protocol.h` and mirrored in `python/radar_protocol.py`.

| Direction | Verb | Name | Arguments / return |
| --- | --- | --- | --- |
| MCU → Linux | notify | `radar_sample` | `mcu_scan_id, sample_index, angle_deg, distance_mm, status, echo_us, offset_ms` (7 × int32) |
| MCU → Linux | notify | `radar_scan_done` | `mcu_scan_id, sample_count, sweep_ms, period_ms` |
| MCU → Linux | notify | `radar_heartbeat` | `uptime_ms, scans_completed, servo_ok, last_status` (every 1 s) |
| Linux → MCU | call | `radar_get_config` | returns 17 × int32: protocol_version, start_deg, step_deg, count, min/max_range_mm, settle_ms, return_ms, ping_interval_ms, echo_rise/width_timeout_us, servo_ok, trig/echo/servo pin, uptime_ms, scans_completed |

Every message has a fixed small size (≤ ~45 bytes), well below the Bridge's 256-byte RPC buffer. Nothing large or unbounded crosses the Bridge.

Status codes: `0` ok, `1` no_echo, `2` echo_timeout, `3` too_near, `4` too_far, `5` echo_stuck_high, `6` servo_fault.
Linux adds `7` missing for a slot whose notification never arrived.

## 2. WebSocket (Linux → PC)

Endpoint `ws://<board-ip>:8765/radar` (any path is accepted). `GET http://<board-ip>:8765/health` returns a JSON status.
On connect the server sends `hello`, then the most recent scan (once), then live messages. Per-client queues hold at
most 16 messages; a slow client loses its oldest messages, and memory stays bounded. The client may send `{"type":"ping"}`.

### hello
```json
{"type":"hello","schema":"radar-ros2.scan","schema_version":1,"session_id":"20261201T114304Z-1",
 "server":"radar-ros2 (Arduino UNO Q)",
 "geometry":{"start_deg":-75,"step_deg":15,"count":11,"min_range_mm":20,"max_range_mm":2000},
 "firmware_config":{"protocol_version":1,"count":11,"trig_pin":7,"echo_pin":8,"servo_pin":9,"servo_ok":1,"...":"..."},
 "linux_time":1796125384.41}
```

### scan
```json
{"type":"scan","schema":"radar-ros2.scan","schema_version":1,"session_id":"20261201T114304Z-1",
 "scan_id":969,"mcu_scan_id":972,"complete":true,"linux_time":1796126654.59,
 "sweep_ms":861,"period_ms":1325,
 "geometry":{"start_deg":-75,"step_deg":15,"count":11,"min_range_mm":20,"max_range_mm":2000},
 "sample_count":11,"valid_count":11,
 "samples":[{"sample_index":0,"angle_deg":-75,"distance_mm":1058,"valid":true,"failure_reason":"",
             "status_code":0,"echo_us":6170,"offset_ms":0}, "... 10 more ..."]}
```

| Field | Meaning |
| --- | --- |
| `session_id` | changes when the App restarts. Together with `scan_id` it identifies a scan uniquely |
| `scan_id` | Linux sequence, strictly increasing within a session (even across MCU resets) |
| `mcu_scan_id` | raw MCU counter (restarts at 1 after an MCU reset) |
| `complete` | `true` only if `radar_scan_done` arrived and all 11 slots were received |
| `sweep_ms` | MCU time from the first to the last ping (null if incomplete) |
| `period_ms` | MCU time between the first pings of consecutive scans (null on the first scan) |
| `samples[i].distance_mm` | integer mm if `valid`, otherwise `null` (never 0) |
| `samples[i].failure_reason` | `""` when valid, otherwise one of the names above |
| `samples[i].echo_us` | raw ECHO high time in µs (null if missing) |
| `samples[i].offset_ms` | ping time relative to the scan's first ping |

### heartbeat (1 Hz)
```json
{"type":"heartbeat","schema_version":1,"session_id":"...","linux_time":...,"clients":1,
 "mcu_alive":true,"mcu_last_seen_s":0.04,"servo_ok":true,"firmware_config_ok":true,
 "scans_sent":946,"last_scan_id":946,"last_valid_count":11,"failure_counts":{"echo_timeout":20},
 "assembler":{"samples":10335,"duplicate_samples":0,"...":0}}
```

## 3. PC-side validation rules (C++: `ScanValidator::validate`, `src/scan_schema.cpp`)

The PC receiver is the C++17 node `radar_ws_receiver` (Boost.Beast WebSocket client, Boost.JSON parser). Its
validator is a port of the former Python `scan_schema.py`; its decisions and values are pinned by a golden master
recorded from the Python code before it was removed (`test/fixtures/schema_golden_python_v1.json`: 65 cases,
150 messages including 55 real powered-hardware scans; `test_scan_schema.cpp`). The protocol itself is unchanged.

| Condition | Result |
| --- | --- |
| malformed JSON (or nesting deeper than 32) | rejected `bad_json` |
| wrong `type` / `schema_version`, missing fields | rejected (`not_a_scan`, `schema_version`, `missing_field`) |
| `geometry` not an object, or `start_deg` / `step_deg` / `count` not numbers, `step_deg` ≤ 0 | rejected `bad_geometry` |
| `samples` not a list | rejected `bad_samples` |
| `geometry.count`, `sample_count` or `len(samples)` ≠ 11 (a structurally incomplete scan) | rejected `sample_count` |
| fan differs from −75° + i·15° by > 0.5° at either end (`expected_start_deg`, `expected_step_deg`) | rejected `geometry_mismatch` (new explicit check; before, geometry was only checked for self-consistency) |
| a sample is not an object, lacks a required field, or `angle_deg` is not a number | rejected `bad_sample` |
| `sample_index` not an integer / out of range / repeated | rejected `bad_index` / `duplicate_index` |
| `angle_deg` differs from `start + i·step` by > 0.5° | rejected `angle_mismatch` |
| `scan_id` not an integer | rejected `bad_scan_id` |
| `scan_id` ≤ last accepted id of the same session (the last 16 sessions are remembered) | rejected `duplicate_scan_id` |
| samples out of order | accepted, re-ordered by `sample_index` |
| `complete: false` with all 11 slots (board-flagged missing slots) | accepted, missing slots are invalid (`NaN`) |
| `valid: true` but distance outside 0.02–2.0 m | that slot becomes invalid (`too_near`/`too_far`) |

LaserScan range encoding (REP 117, ROS Enhancement Proposal 117: invalid-range convention): valid → metres
(`distance_mm / 1000`, never interpolated). `echo_timeout`, `too_far` → `+inf`. `too_near` → `-inf`. Everything else
(`no_echo`, `echo_stuck_high`, `servo_fault`, `missing`, `invalid`, unknown reasons) → `NaN`.

Intentionally stricter than the Python code (inputs the board never sends): JSON booleans are not accepted as
numbers (`schema_version: true`, `sample_index: true`), strings are not converted to numbers (`count: "11"`), and a
non-numeric `angle_deg` is rejected instead of raising an internal error that used to drop the connection.

The hello message is checked too (`check_hello`): a schema version or geometry that differs from the expected one
is logged as an error and reported as `hello_compatible=false` in `/diagnostics`; the connection stays open and each
scan is still validated on its own. `/radar/scan_info` gained one key, `server` (the hello's `server` string), which
`obstacle_monitor` uses to label mock and replayed data; all other keys keep their order and format.
