# radar-ros2 protocols

Two links: **MCU ↔ Linux** (Arduino Router Bridge, MessagePack RPC over the internal UART) and
**Linux → PC**, either over a WebSocket (JSON text frames, schema `radar-ros2.scan` version 1, §2–3)
or as ROS 2 topics over Wi-Fi/DDS from the board-side ROS 2 node (§4). Both PC paths can run at the same time.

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

## 4. URS RPC (MCU ↔ board-side ROS 2 node) and the DDS topics

Added 2026-12-02 for the DDS path. The firmware serves PROJECT01's polling protocol **in addition** to the
notifications of §1, so PROJECT01's C++ `radar_node` (`board/ros2_ws/src/ultrasonic_radar`) reads it without changes.
Wire format: `sketch/urs_protocol.hpp` (PROJECT01 `radar_protocol.hpp`, unchanged); MCU side: `sketch/urs_rpc.hpp`
(`urs::ScanSnapshotServer`); Linux side: `router_client.cpp` + `scan_data.cpp`, through `/var/run/arduino-router.sock`.

| Direction | Verb | Name | Arguments / return |
| --- | --- | --- | --- |
| Linux → MCU | call | `urs_radar_scan` | `id` → 10 × uint32: version (1), status (0 pending, 1 ready, 2 busy, 3 servo_fault), id, width_deg (150), step_deg (15), count (11), first_tick_ms, sweep_ms, period_ms, age_ms |
| Linux → MCU | call | `urs_radar_read` | `id, first` → 25 × int32: record count (0 = stale ID), then ≤ 4 × (id, sample_index, angle_deg, range_mm, valid 0/1, offset_ms) |

Semantics on this firmware (the MCU scans on its own; PROJECT01's MCU started one scan per ID):

- `id = 0` is the firmware probe: always `busy` with the geometry (`radar_node --check-firmware` prints
  `150 deg / 15 deg / 11 samples`). Without a servo every reply is `servo_fault`.
- A new `id` is bound to the newest completed scan that has not been served yet, or waits (`pending`) for the next one.
  That scan is frozen until the next `id`, so the reads of one scan stay consistent, a scan is never served twice,
  and none is skipped while the node keeps up with the ~1.3 s period.
- `range_mm` = distance if the status is ok, otherwise 0 with `valid = 0`; the node publishes NaN for those slots
  (PROJECT01 encoding). The detailed failure reasons are only in the notification path (§1/§3).
- `sweep_ms` is raised to `last offset + 1` if necessary (PROJECT01 requires every offset < sweep); an unknown first
  `period_ms` is reported as `sweep_ms`, as PROJECT01 did.
- Replies stay below the Bridge's 256-byte limit (designed for PROJECT01). The handlers run in the sketch's main loop
  (`Bridge.provide_safe`). The routes `urs_radar_*` (provided by the MCU) and `radar_*` (registered by the App's
  Python) are different, so the router accepts both; a second client may not register the same route
  (`Route already exists`).

Topics from the board-side `radar_node` (host network in Docker; defaults domain 0, `rmw_fastrtps_cpp`, discovery
`SUBNET`, optional `ROS_STATIC_PEERS`):

| Topic | Type | QoS | Content |
| --- | --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | SensorDataQoS (Best Effort) | 11 slots, frame `radar_link`, −75…+75°/15°, stamp = first ping (receive time − MCU age), invalid = NaN |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Transient Local | `radar_base → radar_link` (identity) |
| `/radar/scan_info` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable, depth 50 | same keys and order as §3's receiver: scan_id (request id), session_id `board-<UTC>`, complete 1, valid_count, sample_count, failure_reasons (`invalid` per invalid slot), distance_mm, sweep_ms, period_ms, server; mcu_scan_id, echo_us, linux_time empty |
| `/radar/connection_status` | `std_msgs/msg/String` | Reliable, Transient Local | `CONNECTING` / `CONNECTED` / `DISCONNECTED` for the node ↔ MCU link (DISCONNECTED after `link_timeout_ms` = 3 s without an RPC answer) |

The PC's `obstacle_monitor` consumes these unchanged (`run_pc.sh --dds`). Do not run the PC WebSocket receiver in the
same ROS domain at the same time: it would publish a second `/scan` and a second parent for `radar_link`.
