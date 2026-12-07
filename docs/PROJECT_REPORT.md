# radar-ros2 project report

UNO Q ultrasonic radar → ROS 2 Jazzy `/scan` published on the board → Wi-Fi/DDS → external PC → obstacle risk,
approach alerts, 10-scan history, CSV and RViz2. All paths are relative to the App folder `~/ArduinoApps/radar-ros2`.
Verification evidence is in [TEST_REPORT.md](TEST_REPORT.md) and `docs/evidence/`.

> **Current state (2026-12-02, §20): DDS is the only transport.** The WebSocket path (App Python stream server, PC
> `radar_ws_receiver`, Bridge notifications) was removed. Sections 3–8 and 18 describe that earlier architecture and
> are kept as the project record; where they differ, §19 and §20 apply. The analysis, RViz2 design and CSV (§9–§13)
> are unchanged. **The DDS path was verified with the real board and Wi-Fi on 2026-12-04** (0.80 Hz, 935 scans in
> about 20 min without a gap; [TEST_REPORT.md §10.3](TEST_REPORT.md)). Survey mode (3 deg, 51 samples) was added and
> run live on 2026-12-07 ([SURVEY_EXPERIMENT.md](SURVEY_EXPERIMENT.md)). The Korean overview for non-specialists is
> the [README](../README.md).

> **Update 2026-12-01 (evening): C++ migration and RViz2 redesign.** The PC's WebSocket receiver / `/scan`
> publisher is now a C++17 `rclcpp` node (§8, §18); the Python receiver was removed after the C++ replacement passed
> all tests. The RViz2 view was redesigned (§9). The board side (sketch, App Lab Python, protocol) is unchanged.
> Post-migration verification is build, mock, recorded-data and GUI only: **live hardware was not retested**
> (sensor and servo powered off), see [TEST_REPORT.md §8](TEST_REPORT.md#8-stage-g-c-migration-and-rviz2-redesign-2026-12-01).
>
> **Update 2026-12-02: DDS path (§19).** A second, optional path: PROJECT01's C++ `radar_node` runs on the UNO Q's
> Linux and publishes `/scan` over Wi-Fi/DDS; the sketch additionally serves PROJECT01's polling RPC. The WebSocket
> path is unchanged. Verified on one host (build, tests, recorded data, GUI); **real board-to-PC DDS not tested**
> ([TEST_REPORT.md §9](TEST_REPORT.md#9-stage-h-dds-path-board-side-ros-2-publisher-2026-12-02)).

## 1. Project purpose

Build a reproducible system in which clicking **Run** in Arduino App Lab starts a physical scanning ultrasonic radar.
The external PC receives the measurements over Wi-Fi, and ROS 2/RViz2 shows live distances, obstacle risk,
approach alerts and the latest 10 scan cycles. Raw and analyzed data are logged to CSV.

The previous project (`radar-app`, `ros2-urs-radar-app`, `~/ros2-urs*`) ran a ROS 2 node in Docker on the board
and sent `/scan` to the PC over DDS on Wi-Fi. This work replaces that transport:

- The App runs only App Lab's own runtime (no extra Docker or ROS on the board).
- The PC needs no Docker and no WSL mirrored networking.
- DDS stays on the PC's localhost.

## 2. Hardware architecture

```mermaid
flowchart LR
  subgraph Board["Arduino UNO Q"]
    STM["STM32U585 MCU (Zephyr)"]
    MPU["QRB2210 Linux (Debian)"]
    STM <-- "internal UART, Router Bridge (MessagePack RPC)" --> MPU
  end
  STM -- "D7 TRIG (3.3 V)" --> HC["HC-SR04"]
  HC -- "ECHO 5 V → divider → D8" --> STM
  STM -- "D9 PWM 50 Hz, 1000-2000 µs" --> SG["SG90 servo (carries the HC-SR04)"]
  PSU["5 V supply"] --> SG
  PSU --> HC
  MPU -- "Wi-Fi wlan0" --> AP["Wi-Fi AP"] --> PC["Windows 11 PC / WSL2"]
```

Pins (unchanged from the original firmware) are in `sketch/radar_config.h`: `kTrigPin=7`, `kEchoPin=8`, `kServoPin=9`.
Valid range 20–2000 mm (`kMinRangeMm`, `kMaxRangeMm`), also unchanged.

## 3. Software architecture

| Layer | Files | Language |
| --- | --- | --- |
| MCU firmware | `sketch/sketch.ino`, `sketch/radar_config.h`, `sketch/radar_protocol.h`, `sketch/sketch.yaml` | C++ (Arduino/Zephyr) |
| Linux App | `python/main.py`, `python/scan_assembler.py`, `python/stream_server.py`, `python/radar_protocol.py`, `app.yaml` | Python 3.13 |
| PC ROS 2 package `radar_ros2_pc`, production nodes | `src/radar_ws_receiver*.cpp`, `src/ws_client.cpp`, `src/scan_schema.cpp`, `src/scan_conversion.cpp` (receiver); `src/obstacle_monitor_node.cpp`, `src/obstacle_analysis.cpp`, `src/marker_builder.cpp`, `src/csv_writer.cpp` (monitor) | **C++17, `rclcpp`** (Boost.Beast WebSocket, Boost.JSON) |
| PC offline tools and configuration | `radar_ros2_pc/mock_radar_server.py`, `replay_radar_server.py`, `mock_scenarios.py`, `offline_server.py`, `launch/radar_pc.launch.py`, tests | Python (not ROS nodes, except the launch file which is configuration) |
| Scripts | `scripts/setup_pc.sh`, `build_pc.sh`, `run_pc.sh`, `test_pc.sh`, `test_board.sh`, `capture_live.sh`, `verify_pc_on_board.sh` | bash |

```mermaid
sequenceDiagram
  participant M as MCU sketch
  participant L as Linux App (main.py)
  participant W as StreamServer :8765
  participant R as radar_ws_receiver (PC, C++)
  participant O as obstacle_monitor (PC, C++)
  L->>M: Bridge.call radar_get_config (retry until OK)
  loop every sample (~86 ms)
    M-->>L: notify radar_sample(id, i, angle, mm, status, echo_us, t)
  end
  M-->>L: notify radar_scan_done(id, 11, sweep_ms, period_ms)
  L->>W: scan JSON (11 slots)
  W-->>R: WebSocket text frame
  R->>R: validate schema v1
  R->>O: /radar/scan_info then /scan (same stamp)
  O->>O: risk + approach + history
  O-->>O: markers, alerts, CSV (async)
```

## 4. Arduino App Lab integration

- `app.yaml` declares the name, icon, description and `ports: [8765]`, and no Bricks (only the base runtime is needed).
  `arduino-app-cli app ports` shows `8765 app.yaml`, and Docker publishes `0.0.0.0:8765->8765/tcp`.
- **Run** flashes the sketch and starts the Python container. `setup()` starts scanning immediately. `main.py`
  registers the Bridge handlers, starts the WebSocket server and checks the firmware with `radar_get_config`
  (`python/main.py:fetch_firmware_config`, line 130). Retries every 2 s are logged with remediation hints.
- Actionable logs (`arduino-app-cli app logs`):
  - start-up stages
  - the first three scans with per-slot distances or reasons
  - a statistics line every 30 s
  - MCU silence > 5 s
  - servo fault and MCU reset
  - port in use
  - client connect and disconnect ("scanning continues")
- Sketch libraries are pinned in `sketch/sketch.yaml`: zephyr 1.0.0, Arduino_RouterBridge 0.4.4, Arduino_HardwareServo 0.0.1, and dependencies.

## 5. MCU scanning algorithm

`sketch/sketch.ino`:

- `scan_step()` (line 135) is a non-blocking state machine driven from `loop()` (line 196) with `millis()`.
- **Returning:** after commanding −75° the MCU waits `kReturnMs = 450` ms.
- **Measuring:** at each of the 11 angles it waits `kSettleMs = 65` ms after the move and ≥ `kPingIntervalMs = 85` ms
  since the last trigger, then calls `read_echo()` (line 51), sends the sample, and moves 15° on.
  After index 10 it returns to −75° and calls `finish_scan()` (line 100).
- `read_echo()` checks ECHO is LOW, sends a 12 µs TRIG pulse, and times the edges with the Zephyr hardware cycle counter
  (`k_cycle_get_32`, the same proven technique as the original firmware). It has separate timeouts:
  6 ms for the rising edge (`no_echo`) and 15 ms for the echo width (`echo_timeout`).
  Distance = `echo_us × 343 / 2000` mm, rounded, then range-checked into `too_near` / `too_far`.
  The longest busy-wait is about 21 ms.
- `SampleStatus` (`sketch/radar_protocol.h:23`) carries distinct failure reasons. That is what made the unpowered-sensor
  situation diagnosable (`no_echo` on every slot), unlike the original firmware's single "invalid" value.
- If `servo.attach()` fails, all-`servo_fault` scans are still sent every 1.4 s so that Linux and the PC can report the fault.
- Measured (powered): sample offsets 0, 86, 171 … 858 ms; sweep ≈ 861 ms; period ≈ 1.31 s.

## 6. Bridge communication

See [PROTOCOL.md §1](PROTOCOL.md#1-bridge-mcu--linux).

- Per-sample `notify` keeps every message fixed and small (7 int32 values) and lets Linux receive data while the sweep is still running.
- `ScanAssembler` (`python/scan_assembler.py:14`) rebuilds scans:
  - It places samples by index, so out-of-order arrival is harmless, and it drops duplicates.
  - If `radar_scan_done` is lost, the scan is flushed as incomplete when the next scan id arrives, or after a 3 s timeout (`check_timeout`, line 93).
  - It detects MCU restarts (the id decreases) and keeps the Linux `scan_id` monotonic.
  - Every emitted scan has 11 slots; missing ones are `failure_reason="missing"`.
- Bridge handlers run on the Bridge thread and never call `Bridge.call` (as the library requires). The config call runs on its own thread.
- Hardware result: 14,378 samples, 0 duplicates, 0 bad index, 0 angle mismatch, 0 late samples, 0 MCU restarts. One incomplete scan (the first, mid-sweep at start-up).

## 7. Wi-Fi data transmission

- `StreamServer` (`python/stream_server.py:25`) runs an asyncio `websockets` server in its own thread, so network I/O never blocks the Bridge.
- Each client gets a bounded queue (16 messages, the oldest is dropped when full). New clients receive `hello` plus the latest scan, never a backlog.
- Server ping interval is 5 s. A 1 Hz heartbeat lets the PC detect a dead link within `data_timeout_s` = 3 s.
- `GET /health` gives JSON diagnostics for `curl`.
- Why WebSocket and not DDS:
  - The PC only makes an outbound TCP connection, which works through WSL2's default NAT, needs no multicast, and needs no Windows firewall inbound rules.
  - The App Lab runtime already ships `websockets`; on the PC, Ubuntu 24.04's `libboost-dev` provides Boost.Beast
    (RFC 6455 WebSocket client for C++), so no extra library has to be vendored.
  - The payload is one about 1.5 kB JSON frame per 1.3 s.

## 8. ROS 2 node architecture

```mermaid
flowchart LR
  WS(("ws://board:8765/radar")) --> RX["radar_ws_receiver (C++17)<br/>RadarWsClient: Boost.Beast<br/>ScanValidator: Boost.JSON"]
  RX -->|"/scan LaserScan (SensorDataQoS)"| MON["obstacle_monitor (C++17)<br/>src/obstacle_monitor_node.cpp"]
  RX -->|"/radar/scan_info DiagnosticArray"| MON
  RX -->|"/radar/connection_status String (transient local)"| MON
  RX -->|"/diagnostics, /tf_static"| D[ ]
  MON -->|/radar/markers| RV[RViz2]
  MON -->|"/radar/obstacle_alert, /radar/risk_level,<br/>/radar/approach_status, /radar/min_distance"| S[ ]
  MON --> CSV[(CSV)]
  MOCK["mock_radar_server / replay_radar_server<br/>(Python offline tools, mode:=mock / replay)"] -.-> WS
```

**radar_ws_receiver** (C++17, `rclcpp`), split into ROS-independent and ROS parts:

| Unit | File | Role |
| --- | --- | --- |
| `RadarWsClient` (pimpl `RadarWsClient::Impl`, per-connection `Session`) | `include/radar_ros2_pc/ws_client.hpp:54`, `src/ws_client.cpp:54`, `:174` | Boost.Beast WebSocket client on one private Asio (Boost.Asio, 비동기 I/O 라이브러리) thread. Each connection attempt is a `Session` object kept alive by its own pending handlers, so late completions of an old connection can never touch a new one. |
| `ScanValidator::validate`, `parse_json_text`, `check_hello`, `scan_info_values` | `src/scan_schema.cpp:111`, `:262`, `:284`, `:324` | schema v1 rules ([PROTOCOL.md §3](PROTOCOL.md#3-pc-side-validation-rules-c-scanvalidatorvalidate-srcscan_schemacpp)), golden-master equal to the former Python validator |
| `to_laser_scan`, `to_scan_info` | `src/scan_conversion.cpp:8`, `:26` | `ValidatedScan` → `LaserScan` (1:1 copy of the 11 slots, float32) and `/radar/scan_info` |
| `class RadarWsReceiver : rclcpp::Node` | `include/radar_ros2_pc/radar_ws_receiver.hpp`, `src/radar_ws_receiver.cpp:40` | parameters, publishers, `on_message` (`:180`), `handle_scan` (`:219`), `handle_hello` (`:264`), `handle_heartbeat` (`:248`), 1 Hz `publish_diagnostics` (`:277`), `stop` (`:113`) |
| `main` | `src/radar_ws_receiver_node.cpp` | `rclcpp::spin`, then `stop()` (joins the network thread) before `rclcpp::shutdown()` |

- **Connection state machine** (`Impl::begin_attempt`, `Session::on_handshake` `:225`, `Session::fail` `:299`,
  `Impl::session_finished`): `CONNECTING` → resolve + TCP connect + opening handshake under one
  `connect_timeout_s` (5 s) deadline → `CONNECTED` → read loop → on any failure `DISCONNECTED` → wait the back-off
  (1 → 2 → 4 → 5 s, reset after a successful connect) → `CONNECTING`. The same sequence and strings as before.
- **Timeouts and keep-alive:** `data_timeout_s` (3 s) without a text/binary frame closes the link with a close frame
  and reconnects (`Session::on_data_timeout` `:271`); the board's 1 Hz heartbeat keeps a healthy link alive. Beast's
  keep-alive pings are sent after `ping_interval_s` (5 s) of silence and the link fails after twice that; server pings
  are answered automatically. Frames larger than `max_message_bytes` (1 MiB) drop the connection. JSON nesting is
  limited to 32.
- **Threading:** WebSocket I/O, JSON parsing, validation and publishing run on the client's thread (rclcpp publishers
  are thread-safe; the ROS executor is never blocked). Counters shared with the 1 Hz diagnostics timer are guarded by one
  mutex. Publishing is skipped once the rclcpp context is shut down (`safe_publish` `:138`).
- **Shutdown:** `RadarWsClient::stop()` (`src/ws_client.cpp:69`) posts the shutdown to the I/O thread (close frame if
  connected, abort otherwise, cancel the back-off timer), waits at most `close_timeout_s` + 1 s, then joins. Measured:
  Ctrl-C ends the whole launch in 0.15 s with every process "finished cleanly".
- It publishes `/radar/scan_info` and then `/scan` with an identical stamp, as before, and, if `tf_parent_frame` is set
  (launch default `base_link`), an identity static TF (Transform, 좌표계 변환) to `radar_link` so that RViz2's Fixed
  Frame exists.

**obstacle_monitor** (C++, `class ObstacleMonitor`, `src/obstacle_monitor_node.cpp:104`), unchanged in its analysis
and CSV behaviour:
  - `on_scan` (line 177) runs the analysis and publishes markers and alerts.
  - `on_info` (line 220) joins metadata for the CSV by stamp (unmatched scans are written after 1 s with derived
    reasons) and derives the `MOCK DATA` / `RECORDED REPLAY` label from the `server` key (`source_label_for`, line 267).
  - `on_connection` (line 244) and `on_timer` (line 256) handle link loss and the 3.5 s data timeout through `expire`
    (line 275). New: while no data flows, the `NO DATA` status follows the link state and is re-sent every second
    (so an RViz started later still shows it).
- The analysis core is ROS-independent: `ObstacleAnalyzer` (`include/radar_ros2_pc/obstacle_analysis.hpp:79`, `src/obstacle_analysis.cpp`). Thresholds and algorithms are unchanged.
- Launch file `launch/radar_pc.launch.py` (`mode:=live|mock|replay`, `rviz`, `csv_output_dir`, `tf_parent_frame`, …). Parameters are in `config/radar_pc.yaml`.

## 9. RViz2 visualization

Redesigned on 2026-12-01 for **measurement accuracy, clarity and readability**. Marker builder:
`src/marker_builder.cpp` (`build_scan_markers` line 308, `build_expired_markers` line 393, `add_guides` line 100,
`add_text_line` line 186, `risk_color` line 255, `history_alpha` line 268). Screenshots: `docs/evidence/rviz/`.

**Design rule.** Only two namespaces carry data, `current_points` and `history`, and their points are exactly the
measured `(range, angle)` of valid samples: polar → `x = r·cos θ`, `y = r·sin θ` in `radar_link`. Nothing is
interpolated, smoothed, extrapolated or added between the 11 directions; invalid samples (±inf, NaN, out of range) get
no point and no ray. Tests check this marker by marker against the input scans (`Markers.NoArtificialMeasurements`,
`test_pipeline`, and on real recorded data `test_replay`).

| Namespace | Marker | Meaning |
| --- | --- | --- |
| `guides` (static, lifetime 0) | LINE_STRIP arcs 0.006 m, LINE_LIST, TEXT, CUBE | thin arcs at 0.5 m (faint red), 1.0 m (faint yellow), 2.0 m (gray); ±75° FOV edges; one tick per measurement direction outside 2 m; labels `0.5m 1.0m 2.0m` outside the fan; sensor body |
| `current_points` | SPHERE_LIST, 0.05 m, bright cyan | valid samples of the current scan; one consistent color (no per-point rainbow) |
| `history` ids 1..9 | SPHERE_LIST, 0.032 → 0.022 m, gray-blue, alpha 0.50 → 0.08 | previous 9 scans (10 cycles with the current one), neutral (not risk colored). Unused ids are always sent as DELETE, so the 11th scan drops the oldest and nothing lingers |
| `nearest` | LINE_STRIP ring, 0.08 m diameter | around (not over) the nearest valid sample, in the current risk color (green/yellow/red; none when UNKNOWN) |
| `approach` | ARROW, magenta, just outside the 2 m arc | points in along the direction classified APPROACHING; DELETE otherwise. It marks a direction only, no 2D track is inferred, and it never covers a measurement |
| `status` ids 0.., 20.., 60.. | TEXT_VIEW_FACING, one marker per word | `DANGER  0.42 m @ +15 deg` (risk color) / `approach … | valid 10/11 | link CONNECTED` / `MOCK DATA` or `RECORDED REPLAY (not the live sensor)` |
| `rays` (only with `show_diagnostic_rays: true`) | LINE_LIST 0.003 m, alpha 0.22 | sensor → measured point, valid samples only |

Data markers have a 3 s lifetime, so they also vanish if the monitor dies. On timeout or link loss the monitor
publishes DELETEALL, the static guides and a gray `UNKNOWN NO DATA` status with the reason and link state.

Findings that shaped the redesign (all verified on screen under WSLg, TEST_REPORT §8.5):

1. **Camera orientation.** The previous `radar.rviz` had `Angle: 1.5708`. RViz2's TopDownOrtho rotates the camera
   about Z, so screen-up is `(−sin a, cos a)`: +1.5708 made **+X point down** (screenshot
   `rviz_OLD_config_forward_points_down.png`). The new config uses `Angle: -1.5708` (forward up, +Y = +75° on the
   left), `X: 0.95` (sensor in the lower part), `Scale: 210` px/m (the whole fan, the arrow and the status fit a
   1280×860 window). The `radar_link` convention and the data are unchanged.
2. **Text spacing.** `rviz_rendering::MovableText` gives every ASCII space a fixed width taken at its default text
   height (about 0.5 m on screen, whatever `scale.z` is). That is why the old status lines were spread across the
   view. A Marker message cannot change it, so each word is now its own marker, laid out with Liberation Sans advance
   widths (the RViz2 font) and centred on the sensor axis (`add_text_line`). Each line always sends its full id range
   (ADD or DELETE), so a shorter line never leaves stale words. The layout follows the default view orientation.
3. **Fixed Frame warning.** Without any TF, RViz2 shows "Global Status: Warn" for Fixed Frame `radar_link`. The
   receiver now publishes an identity static TF `base_link → radar_link` (launch argument `tf_parent_frame`).
4. **No screen overlay.** RViz2 has no built-in screen-fixed text; a plugin (e.g. `rviz_2d_overlay_plugins`) was not
   added. The status is world-fixed text below the sensor, outside the data fan, and documented as such.
5. **Duplicate rendering.** The raw `/scan` LaserScan display is kept for diagnostics but disabled, so points are not
   drawn twice. The RViz render rate (30 fps) is not a data rate: data change at the scan rate (~0.76 Hz).

## 10. Obstacle detection

- `classify_distance` (`src/obstacle_analysis.cpp:41`): d ≤ 0.50 m **DANGER**, d ≤ 1.00 m **WARNING**, else **SAFE**,
  where d is the minimum *valid* range of the scan. A sample is valid only if its range is finite and inside
  [range_min, range_max] (`is_valid_range`, line 37). With no valid sample the result is **UNKNOWN**; invalid samples never become 0 m.
- Hysteresis (`apply_hysteresis`, line 67): escalation is immediate. Lowering a level requires clearing the boundary by
  `hysteresis_m` = 0.05 m. For example, DANGER is kept until d > 0.55 m, and WARNING until d > 1.05 m.
- Thresholds, hysteresis and timeouts are ROS parameters. The monitor refuses to start if warning ≤ danger.

## 11. Approach detection

`ObstacleAnalyzer::update` (`src/obstacle_analysis.cpp:81`), per direction (sample index):

1. Compare the current valid range with the **same direction** in the previous scan.
2. A **qualifying decrease** is 0.05 m ≤ (prev − cur) ≤ 0.75 m. Larger jumps are treated as a new reflector or a spike and reset the run.
3. An invalid sample, a change below 0.05 m, or an increase resets that direction's run.
4. **APPROACHING** when any direction has ≥ 2 consecutive qualifying decreases (`approach_consecutive_scans`). The evidence
   reports the angle, the start and latest distance, the total change and the number of scans.
5. **UNKNOWN** until 3 scans have been seen since the last reset, or if no direction is comparable. Otherwise **NOT_APPROACHING**.
6. The analysis resets on a data gap > 3.5 s, a time jump, a geometry (angle) change, link loss, or data expiry.

This is a per-direction trend of ultrasonic range readings. It does **not** identify objects, track them across
directions, or estimate velocity. A 15° step at 1 m is about 26 cm of lateral spacing, and the HC-SR04 beam is roughly
±15°, so a reading may come from anywhere in that cone.

## 12. Ten-scan accumulation

`ObstacleAnalyzer::history()` is a deque of `HistoryScan` (valid points only) capped at `history_size` = 10.
The current scan plus 9 older ones are drawn. Pushing the 11th scan pops the oldest (`Analysis.HistoryKeepsTenScans`).
The history is cleared on every analysis reset, so stale points from before a link loss never mix with new data.

## 13. CSV logging

Writer: `AsyncCsvWriter` (`src/csv_writer.cpp`).

- A bounded queue (20,000 rows) feeds a background thread that writes and flushes once per batch. `write_row` never touches the disk.
- `create_unique_csv` (line 44) creates files with `O_EXCL`. A name collision gets `_1`, `_2`, …, and an existing file is only ever appended to.
- RFC 4180 quoting.

`radar_raw_<run>.csv`, one row per sample (header `kRawHeader`, `src/obstacle_monitor_node.cpp:39`):

| Column | Meaning |
| --- | --- |
| scan_id, session_id | board scan identity (from `/radar/scan_info`) |
| timestamp, ros_stamp_ns | ISO-8601 UTC and ns of the `/scan` stamp (PC reception time) |
| sample_index, angle_deg | 0..10, −75…+75 |
| distance_mm | integer mm if valid, **empty** if invalid |
| valid | 1/0 |
| failure_reason | `no_echo`, `echo_timeout`, `too_near`, `too_far`, `echo_stuck_high`, `servo_fault`, `missing`, … |
| echo_us | raw echo time from the MCU |
| minimum_distance_m, risk_level, approach_status, connection_status | scan-level analysis repeated per row |

`radar_summary_<run>.csv`, one row per scan, plus `data_expired` event rows (header `kSummaryHeader`, line 43):
scan_id, timestamp, ros_stamp_ns, session_id, mcu_scan_id, complete, sample_count, valid_count,
minimum_distance_m (empty if none), minimum_angle_deg, risk_level, raw_risk_level, approach_status,
approach_angle_deg, approach_change_m, approach_consecutive_scans, history_scans, connection_status, event.

## 14. Measured performance

### 14.1 Baseline values from the previous project (NOT reproduced here; quoted from `~/ros2-urs-rebase.QpSO2t/PROJECT02.md`)

| Date | Previous system | Result |
| --- | --- | --- |
| 2026-11-29 | original radar firmware + ROS node on board | 108 / 110 valid samples |
| 2026-12-01 | same | 0 / 110 valid, 10 scans, period 1.397–1.400 s, cause not identifiable |

### 14.2 Reproduced with the new implementation (this work)

| Metric | Value | Source |
| --- | --- | --- |
| Firmware size | 98,664 B flash, 39,924 B RAM | arduino-cli / app build |
| Samples per scan | 11 (−75…+75°, 15°) | all real captures |
| Sample spacing | 86 ms (85 ms ping interval) | `offset_ms` |
| Sweep / period | 856–872 ms / 1307–1325 ms | captures A + B |
| `/scan` rate on PC side | 0.755 Hz (1.324–1.325 s) | `ros2 topic hz /scan` |
| Unpowered sensor | 0 valid, 9,459 × `no_echo` (sensor had no power, confirmed by user) | board counters |
| Powered sensor | 110/110 (A), 489/495 (B), ≈97.2 % over 412 scans | captures / counters |
| Per-angle repeatability (static, capture A) | 0°: 749–766 mm; +15°: 746–764 mm; −75°: 1013–1076 mm | capture A |
| PC reconnect after outage | 4.6 s (mock: 4 s outage + back-off) | `test_reconnect` |

## 15. Test results

Summary (details and commands in [TEST_REPORT.md](TEST_REPORT.md)):

- Board tests 15/15. Before the migration: PC tests 45/45 test cases in 6 suites, covering all 24 required mock cases.
- After the C++ migration (WSL2 Ubuntu 24.04 x86_64 on the user's PC): **110/110 test cases in 12 suites**, clean
  build with `-Wall -Wextra -Wpedantic` and 0 warnings, ASan/UBSan (AddressSanitizer / UndefinedBehaviorSanitizer,
  메모리·미정의 동작 검사기) clean, TSan (ThreadSanitizer, 데이터 경쟁 검사기) 0 races, GUI smoke tests in RViz2 with
  mock and recorded data.
- Firmware, App Lab release and ROS package builds succeed.
- Real hardware data path verified, unpowered and then powered (before the migration).
- Real data reached ROS `/scan`, alerts and CSV (on the board's own network stack, before the migration). After the
  migration the same recorded real scans were replayed through the C++ pipeline unchanged (`test_replay`).

**Not tested:**
- a separate PC over Wi-Fi (the C++ receiver against the real board: **LIVE HARDWARE NOT RETESTED** after the migration)
- visual confirmation of the servo sweep
- a controlled moving-target approach test
- clicking Run in the App Lab GUI

WSL2 and the RViz2 display, untested before, are now tested with mock and recorded data.

## 16. Known limitations

- **Ultrasonic physics:**
  - wide beam (about 30°), specular reflections and multipath
  - in capture A, isolated one-scan jumps (e.g. −60°: 1059 → 703 → 1036 mm) appear in a static scene
  - soft or angled surfaces produce `echo_timeout`
- The reported angle is the servo command angle, not a measured bearing.
- **Approach detector:**
  - It needs 2 consecutive decreases (about 2.6 s at a 1.31 s period). Very fast approaches beyond 0.75 m per scan are deliberately ignored as jumps.
  - Multipath jumps that happen to decrease twice in a row can still trigger APPROACHING. The real-data events seen
    here (e.g. +45°: 1.46 → 1.09 m) occurred while the scene was changing, so their correctness is unconfirmed.
- **Clock:** `/scan` stamps are PC reception times. There is no clock synchronization; MCU-relative timing is kept in `sweep_ms`, `period_ms` and `offset_ms`.
- **Security:** the WebSocket stream is unauthenticated and plain (LAN use only).
- **First scan:** it is usually incomplete when the App starts mid-sweep, and is flagged accordingly.
- **Verification environment:** before the migration the PC package was verified on arm64 inside a container; the C++
  version was verified on the user's x86_64 WSL2 PC, but only with mock and recorded data.
- **RViz2 text:** world-fixed and laid out for the default view; after rotating the view, reload the config.
- **Source label timing:** `MOCK DATA` / `RECORDED REPLAY` is derived from `/radar/scan_info`; if the very first
  `/scan` is drawn before its metadata arrives, the label follows a few milliseconds later as a separate update.
- **Hostname resolution:** `connect_timeout_s` bounds connection attempts, but a hostname whose DNS lookup hangs can
  delay process exit until `getaddrinfo` returns. Use an IP address for `board_host` (the default).

## 17. Future improvements

- Controlled moving-target experiments to tune `approach_min_decrease_m` and `approach_consecutive_scans`, and a
  per-direction median filter against multipath.
- A bidirectional sweep (no 450 ms return) for about a 40 % higher scan rate. Approach comparisons would need per-direction time deltas.
- Optional token authentication and TLS for the WebSocket (`websockets` supports both).
- Time synchronization (NTP offset in the heartbeat) to stamp `/scan` at measurement time.
- A `sensor_msgs/Range` per direction for other ROS tools (the static TF and the offline replay of
  `docs/evidence/*.json` captures are done).
- A screen-fixed status overlay if an RViz2 overlay plugin becomes acceptable as a dependency.

## 18. C++ migration of the PC receiver (2026-12-01)

**Why and what.** All production ROS 2 publishers/subscribers on the PC are now C++17/`rclcpp`. The Python
`radar_ros2_pc/ws_receiver.py` (rclpy + `websockets`) and `radar_ros2_pc/scan_schema.py` were replaced by
`radar_ws_receiver` (same executable and node name, same parameters, topics, message types, QoS, status strings and
`/radar/scan_info` format) and removed once the C++ node passed every test. `obstacle_monitor` kept its analysis and CSV
logic; it changed only in its markers (§9) and the status refresh.

**Dependencies (Ubuntu 24.04 packages, nothing vendored):** Boost.Beast/Asio (`libboost-dev`, header-only) for the
RFC 6455 WebSocket client, Boost.JSON (`libboost-json-dev`) for parsing, `rclcpp`, `tf2_ros`, the message packages.
Boost.JSON was chosen over e.g. nlohmann-json because it is part of the same Boost installation, keeps
int64/uint64/double/bool distinct (needed for the `isinstance(x, int)`-style checks) and was already installed.

**How equivalence was established.** Before anything was changed, the original Python validator and the receiver's
`scan_info` formatting were run on 150 messages (all mock scenarios and faults, the board fixtures, the 55 recorded
powered-hardware scans and 40 edge cases) and the results stored as a golden master
(`test/fixtures/schema_golden_python_v1.json`, generator kept in `docs/evidence/migration/`). The C++ validator
reproduces every decision and value bit-exactly (`SchemaGolden.MatchesOriginalPythonValidator`), including REP 117
encodings, banker's rounding of fractional millimetres, the upper-median `time_increment` and Python's float `repr`
in `linux_time`. The old launch integration tests (`test_pipeline`, `test_reconnect`) run unchanged against the C++
node, and the test now asserts that the installed `radar_ws_receiver` is an ELF binary.

**Deliberate differences** (documented in PROTOCOL.md §3): explicit `geometry_mismatch` check against −75°/15°;
booleans and strings are no longer coerced to numbers; a non-numeric `angle_deg` is a `bad_sample` rejection (the
Python node raised and dropped the connection); the session memory is bounded (16); `/radar/scan_info` has the
extra key `server`; `/diagnostics` has extra keys; the node exits with code 0 on Ctrl-C (the Python node: −2).

**Abbreviations.**

| Term | Full term | 설명 |
| --- | --- | --- |
| QoS | Quality of Service | 토픽 통신 품질 정책 (Reliable/Best Effort, Volatile/Transient Local, depth) |
| DDS | Data Distribution Service | ROS 2의 발행/구독 미들웨어 |
| TF | Transform (tf2) | 좌표계 간 변환 트리 |
| REP | ROS Enhancement Proposal | ROS 표준 규약 문서 (REP 117: 무효 거리 표기) |
| JSON | JavaScript Object Notation | 텍스트 데이터 형식 |
| RFC 6455 | Request for Comments 6455 | WebSocket 프로토콜 표준 |
| Asio / Beast | Boost.Asio / Boost.Beast | C++ 비동기 네트워크 I/O / HTTP·WebSocket 라이브러리 |
| ELF | Executable and Linkable Format | 리눅스 실행 파일 형식 (C++ 바이너리 확인에 사용) |
| ASan / UBSan / TSan | Address / UndefinedBehavior / Thread Sanitizer | 메모리 오류 / 미정의 동작 / 데이터 경쟁 검사기 |
| ASLR | Address Space Layout Randomization | 주소 공간 무작위화 (TSan 실행 시 비활성화 필요) |
| WSLg | Windows Subsystem for Linux GUI | WSL에서 리눅스 GUI(RViz2) 표시 |
| FOV | Field of View | 센서 시야각 (±75°) |
| CSV | Comma-Separated Values | 쉼표 구분 텍스트 표 |
| HUD | Heads-Up Display | 화면 고정 정보 표시 (RViz2 기본 기능에는 없음) |

## 19. DDS path: board-side ROS 2 C++ publisher (PROJECT01 reuse, 2026-12-02)

**Goal (user decision).** A ROS 2 Jazzy C++ node on the UNO Q's Linux publishes `/scan` directly; the PC's C++
`obstacle_monitor` subscribes over Wi-Fi/DDS. PROJECT01's board publisher is reused first, PROJECT02's analysis,
RViz2 and CSV are kept, and the WebSocket path is not removed. No UART adapter, USB gadget or usbipd-win.

**Why the firmware serves PROJECT01's RPC (option A).** PROJECT01's `radar_node` polls the MCU with `urs_radar_scan`
/ `urs_radar_read`, which the PROJECT02 sketch did not provide. Making the node consume PROJECT02's notifications
instead would collide with the App's Python, which registers those routes (`arduino-router` rejects a second
registration: `Route already exists`). So the sketch now serves both: notifications for the App (unchanged) and
PROJECT01's polling RPC for `radar_node`, on different routes.

| Unit | File | Role |
| --- | --- | --- |
| `urs::ScanSnapshotServer` | `sketch/urs_rpc.hpp:25` (`add_sample` :30, `complete_scan` :39, `scan_status` :54, `read_samples` :86) | pure C++ (no Arduino headers, unit-tested on the PC): keeps the latest complete scan, binds a new request ID to the newest unserved scan and freezes it while the node reads |
| sketch integration | `sketch/sketch.ino:31`, `:110`, `:119`, `:150`–`151`, `:207`–`211` | feeds every sample and scan end into the server; registers the two RPCs with `Bridge.provide_safe` (main loop, no data race with the scan state machine) |
| wire format | `sketch/urs_protocol.hpp` | PROJECT01 `radar_protocol.hpp`, unchanged; shared by MCU and node |
| `radar_node` | `board/ros2_ws/src/ultrasonic_radar/src/radar_node.cpp:45` | PROJECT01 node (polling `poll_scan` :113, `publish_scan` :218, probe :271), plus `/radar/scan_info` (`make_scan_info` :167) and `/radar/connection_status` (`set_link` :155) for the PC's monitor; parameters `publish_scan_info`, `link_timeout_ms` |
| RPC client and scan validation | `router_client.cpp:66`, `scan_data.cpp:9`, `:26` | PROJECT01, unchanged |
| deployment | `board/Dockerfile`, `board/Dockerfile.dockerignore`, `board/docker-compose.yml`, `scripts/board_ros2.sh` | PROJECT01's Docker/Compose setup: host network, read-only Router socket, DDS defaults (domain 0, Fast DDS, SUBNET, optional static peers); own image name `radar-ros2-board:jazzy` |
| PC side | `launch/radar_pc.launch.py` (`mode:=dds`), `scripts/run_pc.sh --dds [--peer IP] [--domain N]`, `scripts/common_pc.sh` (`ros_dds_subnet`, `warn_if_wsl_nat`) | only `obstacle_monitor` (+ RViz2); SUBNET discovery; NO DATA after 4.5 s; read-only warning when WSL2 is in NAT mode |

**Data semantics on the DDS path.** `/scan` keeps the 11 slots and geometry; valid ranges are exactly
`distance_mm / 1000`; invalid slots are NaN (PROJECT01 encoding: the URS RPC carries only valid/invalid). The stamp
is the first ping time on the board's clock (`receive time − age_ms`). `/radar/scan_info` uses the receiver's keys,
so the PC's CSV joins it (scan_id = node request id, session `board-<UTC>`, failure_reason `invalid`). The TF parent
of `radar_link` is `radar_base` (PROJECT01); the WebSocket receiver uses `base_link`, so the two PC paths must not
run in one domain at the same time.

**Resource cost on the MCU.** Flash 105,792 B (+7,120 B), RAM 42,960 B (+3,028 B, 16 % of 256 KiB);
compiler warnings unchanged (the same 2 come from `Arduino_HardwareServo`).

**Findings from the investigation.** Same PC and board subnet (wired 192.168.0.31, board Wi-Fi 192.168.0.194), but
WSL2 runs in NAT mode and the Ethernet profile is Public: board-to-PC DDS needs mirrored networking and firewall rules
(user actions, described in README §3.2). Fast DDS is the RMW on both sides. In 30 s runs on WSL, timer-driven test
senders (PROJECT01's mock and PROJECT02's Python mock) occasionally paused about 3 s; recorded send times showed the
pause in the sender, while DDS delivered every published sample within 1 ms (Reliable and Best Effort, SUBNET and
LOCALHOST). The cause was not determined; the DDS-mode timeout of 4.5 s tolerates one lost scan.

**Not done / limits.** The board image was not built (Docker engine not running on the PC, board offline); the sketch
was compiled, not flashed; no real board-to-PC DDS traffic was observed. The detailed failure reasons are not
carried over DDS. RViz's link label shows the node ↔ MCU link, not the Wi-Fi link (a lost Wi-Fi link appears as
NO DATA after the timeout).

## 20. WebSocket removed: DDS as the only transport (2026-12-02)

**Goal (user decision).** "웹소켓 지우고 전부 DDS로": remove the WebSocket path entirely and use the board-side
`radar_node` over DDS for everything, including mock and replay. Work is on branch `feature/dds-only`, based on the
checkpoint commit `c9e7614` (both paths), so the removal can be reverted.

**Removed.** App Python stream server and scan assembler (`python/stream_server.py`, `scan_assembler.py`,
`radar_protocol.py`; `python/main.py` now only calls `App.run()`, as in PROJECT01); the sketch's Bridge notifications,
heartbeat and `radar_get_config` (the sketch only serves URS RPC); the PC receiver (`radar_ws_receiver`, WebSocket
client, schema validator, LaserScan conversion, Boost.Beast/JSON dependency); the Python mock and replay WebSocket
servers; their tests and the golden-master fixture; the board-side Python tests and the WebSocket capture tools
(`test_board.sh`, `capture_live.sh`, `verify_pc_on_board.sh`); `test_dds.sh` (merged into `test_pc.sh`); port 8765
in `app.yaml`. Hardware recordings that existed only as test fixtures were moved to `docs/evidence/`
(`board_live_capture_20261201.json`, `board_assembler_scan.json`); no evidence was deleted.

**New or changed.**

| Unit | File | Role |
| --- | --- | --- |
| sketch | `sketch/sketch.ino:97` (`record_sample`), `:102` (`finish_scan`), `:111`, `:163`–`164` | scans feed only `urs::ScanSnapshotServer`; the two URS RPCs are the only routes. Without a servo nothing is measured and `urs_radar_scan` answers `servo_fault` (`:115`) |
| `mcu_sim` | `board/ros2_ws/src/ultrasonic_radar/src/mcu_sim.cpp:77` (`SimulatedMcu`), `:99` (`advance`), `:153` (`main`) | simulated MCU behind a Router-like Unix socket, answering with the firmware's own `urs_rpc.hpp`; scans from `*.urs.txt` at recorded timing × speed, loop, Router outage (`--drop-after`, `--down-time`), clean exit on SIGINT/SIGTERM |
| `radar_node` | `radar_node.cpp:93`, `:111` | parameter `source` (`MOCK` / `REPLAY`): `server` text and `session_id` `board-<source>-<UTC>`, so simulated data are labeled on the PC |
| launch | `pc/ros2_ws/src/radar_ros2_pc/launch/radar_pc.launch.py:33` (`_simulated_board`), `:60` | `source:=board` (default: monitor + RViz2 only), `source:=mock` / `source:=replay` (mcu_sim + the board's `radar_node` on the PC, then the same DDS topics) |
| scripts | `scripts/run_pc.sh`, `common_pc.sh`, `build_pc.sh`, `test_pc.sh`, `setup_pc.sh`, `capture_to_urs.py` | one workspace `pc/ros2_ws` builds `radar_ros2_pc` and `ultrasonic_radar`; live = SUBNET discovery, mock/replay = LOCALHOST; `--replay` converts capture JSON; `--host` stops with an explanation |
| config | `config/radar_pc.yaml` | receiver section removed; `scan_timeout_s` 4.5 s by default (Best Effort over Wi-Fi) |

**Data semantics, now for all modes.** Invalid slots are `NaN` in `/scan` (previously `+inf` / `-inf` / `NaN` by
reason on the WebSocket path) and `failure_reason=invalid` in the CSV; the MCU's detailed reasons and `echo_us` no
longer leave the MCU. `scan_id` is `radar_node`'s request id. The only TF parent of `radar_link` is `radar_base`;
`base_link` and the launch argument `tf_parent_frame` are gone. The demo data were exported once from the former
mock's `demo` scenario (`sim/demo.urs.txt`); the other synthetic scenarios and the protocol-fault injection of the
old mock were specific to the WebSocket schema and were dropped.

**Resource cost on the MCU.** Flash 101,540 B, RAM 41,296 B (both paths: 105,792 B / 42,960 B; WebSocket only:
98,672 B / 39,932 B). The same 2 warnings from `Arduino_HardwareServo`.

**Defect found while testing.** `mcu_sim` released the scans of a whole outage at once on the first request after
it and counted them towards the next outage, so the next outage started immediately (seen as `test_reconnect`
failure: no scan after the outage). Fixed: the backlog is consumed before the next outage is scheduled.

**Not done / limits.** Live hardware not tested (sensor and servo off; sketch compiled, not flashed; board image not
built; no board-to-PC Wi-Fi DDS). New live recordings for replay: `ros2 bag record` of the DDS topics (README §4); a
converter from bag or CSV to `*.urs.txt` does not exist.
