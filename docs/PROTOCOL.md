# radar-ros2 protocols

Two links: **MCU ↔ board Linux**, PROJECT01's polling "URS RPC" over the Arduino Router (MessagePack RPC on the
internal UART, §1), and **board → PC**, ROS 2 topics over Wi-Fi/DDS published by the board-side C++ `radar_node`
(§2). The simulated MCU used for mock and replay serves the same RPC from text files (§3).

> Removed 2026-12-02: the Bridge notifications `radar_sample` / `radar_scan_done` / `radar_heartbeat`, the call
> `radar_get_config`, the WebSocket stream `ws://<board>:8765/radar` (JSON schema `radar-ros2.scan` v1) and the PC
> receiver's validation rules. They are documented in the git history (`docs/PROTOCOL.md` at `c9e7614`).

## 1. URS RPC (MCU ↔ board-side ROS 2 node)

Wire format: `sketch/urs_protocol.hpp` (PROJECT01 `radar_protocol.hpp`, unchanged); MCU side: `sketch/urs_rpc.hpp`
(`urs::ScanSnapshotServer`, pure C++, unit-tested on the PC); Linux side: `router_client.cpp` + `scan_data.cpp` of
PROJECT01's `radar_node` (`board/ros2_ws/src/ultrasonic_radar`), through `/var/run/arduino-router.sock`.

| Direction | Verb | Name | Arguments / return |
| --- | --- | --- | --- |
| Linux → MCU | call | `urs_radar_scan` | `id` → 10 × uint32: version (1), status (0 pending, 1 ready, 2 busy, 3 servo_fault), id, width_deg (150), step_deg (15), count (11), first_tick_ms, sweep_ms, period_ms, age_ms |
| Linux → MCU | call | `urs_radar_read` | `id, first` → 25 × int32: record count (0 = stale ID), then ≤ 4 × (id, sample_index, angle_deg, range_mm, valid 0/1, offset_ms) |

Semantics on this firmware (the MCU scans on its own; PROJECT01's MCU started one scan per ID):

- `id = 0` is the firmware probe: always `busy` with the geometry (`radar_node --check-firmware` prints
  `150 deg / 15 deg / 11 samples`). Without a servo every reply is `servo_fault` and nothing is measured.
- A new `id` is bound to the newest completed scan that has not been served yet, or waits (`pending`) for the next one.
  That scan is frozen until the next `id`, so the reads of one scan stay consistent, a scan is never served twice,
  and none is skipped while the node keeps up with the ~1.3 s period. Scans completed while nobody polls (node
  stopped, Router restarting) are replaced; only the newest is served afterwards.
- `range_mm` = distance if the MCU status is ok, otherwise 0 with `valid = 0`. The MCU's detailed status (no echo,
  echo timeout, too near, too far, echo stuck high; `sketch/radar_protocol.h`) stays on the MCU.
- `sweep_ms` is raised to `last offset + 1` if necessary (PROJECT01 requires every offset < sweep); an unknown first
  `period_ms` is reported as `sweep_ms`, as PROJECT01 did.
- Replies stay below the Bridge's 256-byte limit (designed for PROJECT01). The handlers run in the sketch's main loop
  (`Bridge.provide_safe`). No other route is registered by the App (its Python only runs `App.run()`).

## 2. DDS topics (board → PC)

Published by `radar_node` (Docker, host network). Defaults on both sides: `ROS_DOMAIN_ID=0`,
`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, optional `ROS_STATIC_PEERS`.

| Topic | Type | QoS | Content |
| --- | --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | SensorDataQoS (Best Effort, Volatile, depth 5) | 11 slots, frame `radar_link`, −75…+75°/15°, range 0.02–2.0 m, `scan_time` = period, `time_increment` from the offsets, stamp = first ping (receive time − MCU age, board clock). Valid → `range_mm / 1000` (never interpolated); invalid → `NaN` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Reliable, Transient Local | `radar_base → radar_link` (identity) |
| `/radar/scan_info` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable, depth 50 | published just before `/scan` with the same stamp; keys in this order: `scan_id` (request id), `session_id`, `mcu_scan_id` (empty), `complete` (`1`), `valid_count`, `sample_count`, `failure_reasons` (`invalid` per invalid slot, empty per valid slot), `distance_mm` (mm per valid slot), `echo_us` (empty), `linux_time` (empty), `sweep_ms`, `period_ms`, `server` |
| `/radar/connection_status` | `std_msgs/msg/String` | Reliable, Transient Local, depth 1 | `CONNECTING` / `CONNECTED` / `DISCONNECTED` for the node ↔ MCU link (DISCONNECTED after `link_timeout_ms` = 3 s without an RPC answer; the node reconnects by itself) |

`session_id` is `board-<UTC start>`; with `radar_node` parameter `source` it is `board-<source>-<UTC>` (the PC
launch file sets `MOCK` / `REPLAY` when the simulated MCU is used, and PROJECT01's built-in mock gives `board-mock-`).
`server` names the source; the PC's `obstacle_monitor` labels data whose `server` contains `MOCK` or `REPLAY` as
`MOCK DATA` / `RECORDED REPLAY` in RViz2. Only one `/scan` publisher may run per ROS domain.

## 3. Simulated MCU and the replay file (`mcu_sim`, `*.urs.txt`)

`mcu_sim SOCKET --urs FILE [--speed X] [--loop] [--drop-after N --down-time S]` (board package, also built on the
PC) listens on a Unix socket like the Arduino Router and answers `$/reset`, `urs_radar_scan` and `urs_radar_read`
with `urs::ScanSnapshotServer`, i.e. the firmware's own code. Scans become "complete" at their recorded period
divided by `--speed`. `--drop-after N` removes the socket after every N scans for S seconds (Router outage test).
It is a test and demo tool: its data are labeled as not coming from the live sensor.

File format, one line per complete scan, `#` lines are comments:

```text
period_ms sweep_ms  status_0 distance_mm_0 offset_ms_0  ...  status_10 distance_mm_10 offset_ms_10
```

`status` is the MCU status (0 = valid; any other value makes the slot invalid), `distance_mm` is used only when the
status is 0, `offset_ms` is the ping time relative to the first ping. `scripts/capture_to_urs.py` converts the
recorded capture JSON files in `docs/evidence/` (WebSocket-era recordings of the real board) into this format;
`run_pc.sh --replay FILE.json` does it automatically. Shipped files: `sim/demo.urs.txt` (synthetic, 40 scans) and
`sim/recorded_capture2.urs.txt` (45 real scans from `docs/evidence/powered_capture_2_long.json`).
