# radar-ros2 project report

UNO Q ultrasonic radar → Wi-Fi WebSocket stream → ROS 2 Jazzy on an external PC → obstacle risk, approach
alerts, 10-scan history, CSV and RViz2. All paths are relative to the App folder `~/ArduinoApps/radar-ros2`.
Verification evidence is in [TEST_REPORT.md](TEST_REPORT.md) and `docs/evidence/`.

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
| PC ROS 2 package `radar_ros2_pc` | `pc/ros2_ws/src/radar_ros2_pc/` | C++17 (analysis, monitor, CSV, markers), Python (network receiver, mock) |
| Scripts | `scripts/setup_pc.sh`, `build_pc.sh`, `run_pc.sh`, `test_pc.sh`, `test_board.sh`, `capture_live.sh`, `verify_pc_on_board.sh` | bash |

```mermaid
sequenceDiagram
  participant M as MCU sketch
  participant L as Linux App (main.py)
  participant W as StreamServer :8765
  participant R as radar_ws_receiver (PC)
  participant O as obstacle_monitor (PC)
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
  - The App Lab runtime already ships `websockets`, and Ubuntu 24.04 provides `python3-websockets`.
  - The payload is one about 1.5 kB JSON frame per 1.3 s.

## 8. ROS 2 node architecture

```mermaid
flowchart LR
  WS(("ws://board:8765/radar")) --> RX["radar_ws_receiver<br/>radar_ros2_pc/ws_receiver.py"]
  RX -->|"/scan LaserScan (Best Effort)"| MON["obstacle_monitor<br/>src/obstacle_monitor_node.cpp"]
  RX -->|"/radar/scan_info DiagnosticArray"| MON
  RX -->|"/radar/connection_status String (latched)"| MON
  RX -->|/diagnostics| D[ ]
  MON -->|/radar/markers| RV[RViz2]
  RX -->|/scan| RV
  MON -->|"/radar/obstacle_alert, /radar/risk_level,<br/>/radar/approach_status, /radar/min_distance"| S[ ]
  MON --> CSV[(CSV)]
  MOCK["mock_radar_server<br/>(mode:=mock)"] -.-> WS
```

- **radar_ws_receiver** (Python, `RadarReceiver` in `radar_ros2_pc/ws_receiver.py:37`): asyncio client thread, data timeout and
  reconnect back-off of 1→5 s. Validation is in `ScanValidator.validate` (`radar_ros2_pc/scan_schema.py:43`). It publishes
  `/radar/scan_info` and then `/scan` with an identical stamp (`_handle_scan`, line 172). Python was chosen here
  because it handles the WebSocket client without extra C++ dependencies.
- **obstacle_monitor** (C++, `class ObstacleMonitor`, `src/obstacle_monitor_node.cpp:103`):
  - `on_scan` (line 171) runs the analysis and publishes markers and alerts.
  - `on_info` (line 213) joins metadata for the CSV by stamp. Unmatched scans are written after 1 s with derived reasons.
  - `on_connection` (line 229) and `on_timer` (line 238) handle link loss and the 3.5 s data timeout through `expire` (line 245).
- The analysis core is ROS-independent: `ObstacleAnalyzer` (`include/radar_ros2_pc/obstacle_analysis.hpp:79`, `src/obstacle_analysis.cpp`).
- Launch file `launch/radar_pc.launch.py` (`mode:=live|mock`, `rviz`, `csv_output_dir`, …). Parameters are in `config/radar_pc.yaml`.

## 9. RViz2 visualization

`rviz/radar.rviz`: Fixed Frame `radar_link`, TopDownOrtho view, 0.25 m grid, axes, `/scan` (Best Effort, white
flat squares), and `/radar/markers`. Marker builder: `src/marker_builder.cpp` (`build_scan_markers` line 113,
`build_expired_markers` line 219, `risk_color` line 104).

| Namespace | Marker | Meaning |
| --- | --- | --- |
| `zones` | LINE_STRIP arcs, LINE_LIST edges, CUBE, TEXT | 0.5 m (red), 1.0 m (yellow), 2.0 m (gray) arcs over the ±75° fan, sensor body |
| `rays` | LINE_LIST | one ray per slot, colored by that sample's zone. Invalid directions are faint gray to 2 m |
| `current_points` | SPHERE_LIST | valid samples of the current scan, green/yellow/red by distance |
| `history` | SPHERE_LIST ids 1..15 | previous 9 scans, blue, alpha falling with age. Unused ids are DELETEd, so the 11th scan really removes the oldest |
| `nearest` | SPHERE | minimum valid distance, in the **current risk color** (green/yellow/red; gray when UNKNOWN) |
| `approach` | ARROW (magenta) | direction classified APPROACHING |
| `status` | TEXT_VIEW_FACING | `DANGER 0.42 m @ +15 deg` / `APPROACHING +0 deg -0.24 m in 2 scans` / `valid 10/11 history 10 scan 123 link CONNECTED` |

Data markers have a 3 s lifetime, so they also vanish if the monitor dies. On timeout or link loss the monitor
publishes DELETEALL, the static zones and a gray `UNKNOWN NO DATA` text.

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

- Board tests 15/15. PC tests 45/45 test cases in 6 suites, covering all 24 required mock cases.
- Firmware, App Lab release and ROS package builds succeed.
- Real hardware data path verified, unpowered and then powered.
- Real data reached ROS `/scan`, alerts and CSV (on the board's own network stack).

**Not tested:**
- a separate PC over Wi-Fi
- WSL2
- RViz2 display
- visual confirmation of the servo sweep
- a controlled moving-target approach test
- clicking Run in the App Lab GUI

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
- **Verification environment:** the PC package was verified on arm64 inside a container, not on an x86_64 WSL2 PC.

## 17. Future improvements

- Controlled moving-target experiments to tune `approach_min_decrease_m` and `approach_consecutive_scans`, and a
  per-direction median filter against multipath.
- A bidirectional sweep (no 450 ms return) for about a 40 % higher scan rate. Approach comparisons would need per-direction time deltas.
- Optional token authentication and TLS for the WebSocket (`websockets` supports both).
- Time synchronization (NTP offset in the heartbeat) to stamp `/scan` at measurement time.
- Publish a static TF and a `sensor_msgs/Range` per direction for other ROS tools.
- Offline replay of `docs/evidence/*.json` captures through the mock server for regression tests on real data.
