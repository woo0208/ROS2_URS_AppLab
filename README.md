# Radar ROS 2 Stream (UNO Q ultrasonic radar → ROS 2 Jazzy / RViz2 over DDS)

An Arduino UNO Q sweeps an HC-SR04 ultrasonic sensor on an SG90 servo across **−75° … +75° in
15° steps (11 samples per scan)**. A C++ ROS 2 Jazzy node on the UNO Q's own Linux (`radar_node`, reused from
PROJECT01, in Docker) reads every scan from the MCU through the Arduino Router and publishes
`sensor_msgs/LaserScan` on **`/scan` directly over Wi-Fi/DDS** (DDS, Data Distribution Service: ROS 2의 통신
미들웨어). An external PC (Windows 11 + WSL2 Ubuntu 24.04 + ROS 2 Jazzy) subscribes, analyzes obstacle risk and
approach, logs CSV files and shows everything in **RViz2**, started with **one command**. **All ROS 2 nodes are
C++17 (`rclcpp`).**

> **Transport change (2026-12-02):** the former WebSocket path (App Lab Python server on port 8765 + PC receiver
> `radar_ws_receiver`) was removed; DDS is the only transport. The last versions with WebSocket are the local
> commits `9fd4da4` (WebSocket only) and `c9e7614` (WebSocket + DDS). **The DDS path has not yet been verified with
> the real board and Wi-Fi** ([TEST_REPORT §10](docs/TEST_REPORT.md)).

- Detailed design, algorithms and measured results: [docs/PROJECT_REPORT.md](docs/PROJECT_REPORT.md)
- Test evidence (what was actually run, and what was not): [docs/TEST_REPORT.md](docs/TEST_REPORT.md)
- URS RPC, DDS topics and the replay file format: [docs/PROTOCOL.md](docs/PROTOCOL.md)

> The original apps `radar-app` and `ros2-urs-radar-app` are left untouched as backups.
> This App (`~/ArduinoApps/radar-ros2`) is self-contained.

## 1. Hardware

| Device | UNO Q connection |
| --- | --- |
| HC-SR04 TRIG | **D7** |
| HC-SR04 ECHO | ECHO → 2.2 kΩ → **D8**, D8 → 3.3 kΩ → GND (5 V echo divided to ≈3.0 V) |
| HC-SR04 VCC / GND | 5 V and GND (**the sensor must be powered**: an unpowered sensor gives no echo, every slot invalid) |
| SG90 signal | **D9** (hardware PWM, 1000–2000 µs) |
| SG90 power | stable 5 V supply, GND common with the UNO Q and HC-SR04 |

The pin assignment is the one of the original `radar-app` firmware. The divider values are taken from the original
project's documentation; the physical wiring was not inspected during this work. Pins, geometry and timing are in
`sketch/radar_config.h`. The servo angle convention is 0° = straight ahead (+X in ROS), positive angles
counter-clockwise seen from above (+Y). Set `kReverseServo = true` if your mount turns the other way.

## 2. Software architecture

```text
Arduino UNO Q
  STM32 firmware (C++, Arduino/Zephyr)     sketch/sketch.ino, urs_rpc.hpp    servo sweep + HC-SR04, 11 samples / scan
          |  Arduino Router (MessagePack RPC): urs_radar_scan / urs_radar_read (PROJECT01 polling RPC)
          v
  radar_node (C++17, rclcpp; Docker, host network)   board/ros2_ws/src/ultrasonic_radar
          |  Wi-Fi / DDS: /scan, /radar/scan_info, /radar/connection_status, /tf_static
          v
External PC: WSL2 Ubuntu 24.04 (mirrored networking), ROS 2 Jazzy
  obstacle_monitor (C++17, rclcpp)            pc/ros2_ws/src/radar_ros2_pc
          +-- risk classification (SAFE / WARNING / DANGER / UNKNOWN, hysteresis)
          +-- approach detection (same direction, consecutive scans)
          +-- ten-scan history
          +-- marker generation -> /radar/markers
          +-- CSV logging (background thread)
          v
  RViz2 (rviz/radar.rviz)
```

- The **MCU scans by itself** from `setup()`. It never waits for Linux or for a PC. Each completed scan is kept as a
  snapshot until `radar_node` asks for it; a scan is never served twice or partially ([PROTOCOL §1](docs/PROTOCOL.md)).
- The App Lab Python process (`python/main.py`) only keeps the App running (`App.run()`); no data passes through it.
- Each scan always has **11 slots**. Invalid samples (no echo, out of range, …) are `NaN` in `/scan` and an empty
  distance with `failure_reason=invalid` in the CSV, never 0 m. The URS RPC carries only valid/invalid, so the
  detailed MCU reasons (`no_echo`, `echo_timeout`, …) do not reach the PC.
- **Mock and replay use the same path.** `mcu_sim` (board package) simulates the MCU behind a Router socket with
  the firmware's own `urs_rpc.hpp`; the real `radar_node` reads it and publishes over DDS on the PC itself.

## 3. Installation

### 3.1 UNO Q (Arduino App Lab + Docker)

1. Copy this App to `~/ArduinoApps/radar-ros2` on the board, open **Radar ROS 2 Stream** in App Lab and click
   **Run**. This flashes the sketch and keeps it running. (From a board shell:
   `arduino-app-cli app start ~/ArduinoApps/radar-ros2`.)
2. Docker Compose must be available on the board (as for PROJECT01). Build the board image once, from the App folder:

```bash
bash scripts/board_ros2.sh build            # image radar-ros2-board:jazzy (an existing PROJECT01 image is not touched)
bash scripts/board_ros2.sh check-router     # "Router socket RPC OK"
bash scripts/board_ros2.sh check-firmware   # "Firmware RPC OK: 150 deg / 15 deg / 11 samples"
```

`check-firmware` failing means the App still runs an old sketch: press **Run** in App Lab once more.

### 3.2 External PC (Windows 11 → WSL2 Ubuntu 24.04 → ROS 2 Jazzy)

Copy this App folder into WSL, e.g. `~/radar-ros2`, then:

```bash
cd ~/radar-ros2
bash scripts/setup_pc.sh --check   # lists missing apt packages only
bash scripts/setup_pc.sh           # installs them (sudo; the ROS 2 repo is added only if Jazzy is absent)
bash scripts/build_pc.sh --clean   # builds radar_ros2_pc + the board package (radar_node, mcu_sim) in pc/ros2_ws
bash scripts/test_pc.sh            # optional: all automated tests, no hardware needed (~90 s)
```

Required packages: `ros-jazzy-ros-base ros-jazzy-rviz2 libmsgpack-cxx-dev python3-colcon-common-extensions`, plus
`python3-pytest python3-yaml ros-jazzy-laser-geometry` and the ROS test packages for the tests (see the script).
Run `build_pc.sh --clean` once after updating from a WebSocket version, so that no stale receiver remains in
`install/`. Boost.Beast/JSON and `python3-websockets` are no longer needed.

For live data the PC must receive DDS from the board (one-time, user actions; the scripts only warn):

1. WSL mirrored networking. `%UserProfile%\.wslconfig`:
   ```ini
   [wsl2]
   networkingMode=mirrored
   ```
   then `wsl --shutdown` in PowerShell and reopen the WSL terminal (Windows 11 22H2 or newer).
2. Allow inbound UDP for DDS through the Windows and Hyper-V firewalls. A network marked **Public** blocks
   unsolicited inbound traffic; use a Private profile or explicit rules.

## 4. Startup procedure (one command per side)

```bash
# UNO Q (App running in App Lab), from the App folder
bash scripts/board_ros2.sh run                  # optional: --ros-args -p csv_path:=/data/radar.csv (board/data/)

# PC (WSL2 terminal)
bash scripts/run_pc.sh                          # add --peer 192.168.0.194 if multicast discovery is blocked
```

`run_pc.sh` starts `obstacle_monitor`, CSV logging and RViz2 (via WSLg, Windows Subsystem for Linux GUI: WSL의
리눅스 GUI 지원). Stop with Ctrl-C. Options: `--peer IP` (repeatable, sets `ROS_STATIC_PEERS`), `--domain N`,
`--no-rviz`, `--csv-dir DIR`; other arguments go to `ros2 launch` (e.g. `scan_timeout_s:=6.0`).

Without hardware (everything runs on the PC, DDS limited to localhost):

| Command | Data | Shown in RViz2 as |
| --- | --- | --- |
| `bash scripts/run_pc.sh --mock` | synthetic demo `sim/demo.urs.txt` (target approaches, DANGER, leaves, half the slots invalid), looped | `MOCK DATA (not the live sensor)` |
| `bash scripts/run_pc.sh --replay docs/evidence/powered_capture_2_long.json` | 45 **recorded** real scans, original values and timing | `RECORDED REPLAY (not the live sensor)` |

`--replay` accepts a capture JSON (converted with `scripts/capture_to_urs.py`) or a `.urs.txt` file. Options:
`--replay-speed X` (0.1–50, default 1 = recorded timing), `--replay-loop`, `--mock-speed X`. On the board,
`bash scripts/board_ros2.sh mock` publishes PROJECT01's synthetic scans without the MCU.

To keep a live session for later: `ros2 bag record /scan /radar/scan_info /radar/connection_status /tf_static`, and
`ros2 bag play <bag>` next to `ros2 launch radar_ros2_pc radar_pc.launch.py` (the PC CSV is written in any case).

## 5. Network configuration

- Both sides default to `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (Fast DDS),
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`. They must match (board: environment of `board_ros2.sh` /
  `board/docker-compose.yml`; PC: `run_pc.sh --domain`).
- Board and PC must be on the same subnet without client isolation (no guest Wi-Fi). Find the board IP with
  `hostname -I` on the board.
- If the Wi-Fi drops multicast, use unicast discovery: `run_pc.sh --peer <UNO-Q-IP>` on the PC and
  `ROS_STATIC_PEERS=<PC-IP> bash scripts/board_ros2.sh run` on the board.
- `run_pc.sh` warns (read only) when WSL2 is still in NAT mode: then the board's packets cannot reach WSL.
- `--mock` / `--replay` set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so simulated data never reach the LAN and never
  mix with a real board on the same domain.

## 6. ROS 2 topics

QoS (Quality of Service, 토픽 통신 품질 정책: 신뢰성/내구성/깊이).

| Topic | Type | QoS | Publisher | Content |
| --- | --- | --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | SensorDataQoS: Best Effort, Volatile, depth 5 | radar_node (board) | 11 ranges, frame `radar_link`, angle_min −75°, increment 15° (index 0 = −75°, 5 = 0°, 10 = +75°), range 0.02–2.0 m. Invalid: `NaN`. Stamp = first ping (board clock) |
| `/radar/scan_info` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable, depth 50 | radar_node | scan_id, session_id, valid_count, per-slot `invalid` markers, raw mm, sweep/period ms, `server` (same stamp as `/scan`, published first) |
| `/radar/connection_status` | `std_msgs/msg/String` | Reliable, Transient Local, depth 1 | radar_node | link radar_node ↔ MCU: `CONNECTING` / `CONNECTED` / `DISCONNECTED` (no RPC answer for `link_timeout_ms`, 3 s) |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Reliable, Transient Local | radar_node | identity `radar_base → radar_link`, so RViz2's Fixed Frame exists |
| `/radar/markers` | `visualization_msgs/msg/MarkerArray` | Reliable, depth 10 | obstacle_monitor | guides, current points, 10-scan history, nearest ring, approach arrow, status text |
| `/radar/obstacle_alert` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | obstacle_monitor | risk, min distance and angle, approach state, angle, distance change |
| `/radar/risk_level` | `std_msgs/msg/String` | Reliable | obstacle_monitor | `SAFE` / `WARNING` / `DANGER` / `UNKNOWN` |
| `/radar/approach_status` | `std_msgs/msg/String` | Reliable | obstacle_monitor | `APPROACHING` / `NOT_APPROACHING` / `UNKNOWN` |
| `/radar/min_distance` | `std_msgs/msg/Float32` | Reliable | obstacle_monitor | minimum valid distance (m), `NaN` if none |

Risk defaults: DANGER ≤ 0.50 m, WARNING ≤ 1.00 m, else SAFE; UNKNOWN if no valid sample; 0.05 m hysteresis.
Approach: at least 2 consecutive scan-to-scan decreases ≥ 0.05 m in the same direction. No `/scan` for 4.5 s (one
lost Best Effort scan over Wi-Fi is tolerated) or a link other than `CONNECTED` expires the view. All parameters are
in `pc/ros2_ws/src/radar_ros2_pc/config/radar_pc.yaml`.

**`/scan` is Best Effort on purpose** (sensor data). Subscribe with Best Effort (`rclcpp::SensorDataQoS()`;
`ros2 topic echo /scan` and `ros2 topic hz /scan` do this automatically). A *Reliable* subscriber, e.g. a LaserScan
display added in RViz2 with "Add → By topic" (default Reliable), receives nothing and both sides log
`... incompatible QoS ... Last incompatible policy: RELIABILITY` ([TEST_REPORT §8.4](docs/TEST_REPORT.md)).

## 7. RViz2

`run_pc.sh` loads `pc/ros2_ws/src/radar_ros2_pc/rviz/radar.rviz`: Fixed Frame `radar_link`, **TopDownOrtho view
rotated so that forward (+X, 0°) points up**, sensor at the lower centre, the whole ±75° fan and 2 m range visible,
dark neutral background, subtle 0.25 m grid, only the Displays panel. Design rule: **only measured samples are drawn
as points**; everything else is a visual aid and never adds, moves or interpolates a measurement.

| Element | Meaning |
| --- | --- |
| bright cyan points (0.05 m) | the **current scan**: one point per valid sample at its measured range and angle; invalid samples get no point |
| small faded gray-blue points | the **previous 9 scans** (10 cycles incl. the current one), smaller and fainter with age, neutral color (not risk colored) |
| thin ring (0.08 m) around one point | the **nearest valid sample**, in the current risk color: green SAFE, yellow WARNING, red DANGER |
| short magenta arrow outside the 2 m arc | a direction classified `APPROACHING` (a direction only, no object track); removed when no longer approaching |
| thin arcs 0.5 m (red tint), 1.0 m (yellow tint), 2.0 m (gray); FOV edges; 11 direction ticks; `0.5m 1.0m 2.0m` labels | static guides |
| text below the sensor | `DANGER  0.42 m @ +15 deg` / `approach … | valid 10/11 | link CONNECTED` / `MOCK DATA` or `RECORDED REPLAY` label |

If data stop or the link drops, all data markers are deleted and the status shows `UNKNOWN NO DATA` with the reason
and the link state. The diagnostic displays "raw /scan (Best Effort)" and "radar_link axes" are in the config but
disabled (no double rendering). Faint sensor-to-point rays for valid samples can be enabled with the
`obstacle_monitor` parameter `show_diagnostic_rays: true`.

The status text is world-fixed (RViz2 has no built-in screen overlay) and laid out word by word for the default
view, because RViz2 draws each space of a text marker about 0.5 m wide. If you rotate the view (left-drag in
TopDownOrtho), restore it with **File → Recent Configs → radar.rviz** (answer "No" to saving) or restart `run_pc.sh`.
Data arrive with the scan rate (~0.76 Hz); RViz2 only re-renders at 30 fps.

Manual start: `ros2 run rviz2 rviz2 -d $(ros2 pkg prefix radar_ros2_pc)/share/radar_ros2_pc/rviz/radar.rviz`.
Screenshots: `docs/evidence/rviz/`.

## 8. CSV logging

Files are written by `obstacle_monitor` to `pc/data/` (default of `run_pc.sh`, or `--csv-dir`):
`radar_raw_<YYYYmmdd-HHMMSS>.csv` (one row per sample) and `radar_summary_<...>.csv` (one row per scan, plus
`data_expired` event rows). Every run creates new files (exclusive create, `_1`, `_2` suffixes on collision). Previous
measurements are never overwritten. Writing runs on a background thread. Invalid distances are empty cells, never `0`.
`session_id` tells the source: `board-<UTC>` (live), `board-mock-<UTC>`, `board-replay-<UTC>`; `scan_id` is
radar_node's request id. Columns: [docs/PROJECT_REPORT.md §13](docs/PROJECT_REPORT.md#13-csv-logging). The board can
additionally write PROJECT01's per-sample CSV (`csv_path`, see §4).

## 9. Testing

| Where | Command | What |
| --- | --- | --- |
| PC | `bash scripts/test_pc.sh` | 12 suites. Board package: PROJECT01 tests, URS RPC compatibility judged by PROJECT01's own validator, 45 recorded scans through `mcu_sim` → `radar_node`. PC package: C++ gtest (analysis, CSV, markers), pytest (RViz config), launch tests of the whole system: mock pipeline, recorded replay over UDPv4-only DDS with SUBNET discovery, router outage and recovery, live-board mode |
| UNO Q | `bash scripts/board_ros2.sh test` | builds the board image with the board tests inside (CTest) |

## 10. Troubleshooting

| Symptom | Cause / action |
| --- | --- |
| PC sees no `/scan` (`NO DATA`, `ros2 topic list` without `/scan`) | WSL2 still in NAT mode (`run_pc.sh` warns), Windows/Hyper-V firewall blocks UDP, Public network profile, different `ROS_DOMAIN_ID`, Wi-Fi blocks multicast (`--peer <UNO-Q-IP>` on the PC and `ROS_STATIC_PEERS=<PC-IP>` on the board) |
| `board_ros2.sh run`: `Router socket unavailable` | the App is not running in App Lab (the Router socket exists only then) |
| `check-firmware` fails | the App runs an old sketch: press **Run** in App Lab once to flash the current one |
| radar_node log `UNO Q servo PWM initialization failed` | servo attach failed on D9. Check the servo wiring and power, then restart the App |
| Every slot invalid | HC-SR04 not powered, TRIG (D7) or ECHO (D8) wire open, divider wrong. Check 5 V at the sensor VCC pin. `arduino-app-cli monitor` shows the sketch's start message |
| link `DISCONNECTED` in RViz | radar_node gets no RPC answer: App stopped, sketch crashed, Router restarted. radar_node reconnects by itself |
| `... requesting incompatible QoS ... RELIABILITY` | some subscriber asks for Reliable `/scan`. Set that subscriber (e.g. an RViz LaserScan display) to Best Effort. The publisher stays Best Effort |
| RViz shows nothing | Fixed Frame must be `radar_link`. A `/scan` display must be Best Effort. Check `ros2 topic hz /scan` |
| RViz `Global Status: Warn` (Fixed Frame) | no `/tf_static` from radar_node yet (board node not running or not discovered) |
| Status words in RViz in the wrong order | the view was rotated: reload `radar.rviz` (File → Recent Configs) without saving |
| Topics of `--mock` not visible from another terminal | that terminal needs `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and the same `ROS_DOMAIN_ID` |
| `run_pc.sh --host`: error | the WebSocket path was removed: `run_pc.sh` (DDS) is the live mode now |
| Sketch acts stale after edits | `arduino-app-cli app clean-cache user:radar-ros2 --force`, then restart |
