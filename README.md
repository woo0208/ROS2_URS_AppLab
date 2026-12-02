# Radar ROS 2 Stream (UNO Q ultrasonic radar → ROS 2 Jazzy / RViz2)

An Arduino UNO Q sweeps an HC-SR04 ultrasonic sensor on an SG90 servo across **−75° … +75° in
15° steps (11 samples per scan)**. Clicking **Run** in Arduino App Lab starts the scanning firmware
and a Linux service that streams every scan as JSON over a **WebSocket on port 8765**. An external
PC (Windows 11 + WSL2 Ubuntu 24.04 + ROS 2 Jazzy) connects to that stream, publishes
`sensor_msgs/LaserScan` on **`/scan`**, analyzes obstacle risk and approach, logs CSV files and shows
everything in **RViz2**, all started with **one command**. **All production ROS 2 nodes on the PC are C++17
(`rclcpp`).**

**Second path (DDS, §11):** a C++ ROS 2 Jazzy node on the UNO Q's own Linux (`radar_node`, reused from PROJECT01, in
Docker) reads the MCU through the Arduino Router and publishes `/scan` directly over **Wi-Fi/DDS**; the PC runs only
the analysis and RViz2 (`run_pc.sh --dds`). The WebSocket path stays available; both use the same firmware.

- Detailed design, algorithms and measured results: [docs/PROJECT_REPORT.md](docs/PROJECT_REPORT.md)
- Test evidence (what was actually run, and what was not): [docs/TEST_REPORT.md](docs/TEST_REPORT.md)
- Network message schema and URS RPC: [docs/PROTOCOL.md](docs/PROTOCOL.md)

> The original apps `radar-app` and `ros2-urs-radar-app` are left untouched as backups.
> This App (`~/ArduinoApps/radar-ros2`) is self-contained.

## 1. Hardware

| Device | UNO Q connection |
| --- | --- |
| HC-SR04 TRIG | **D7** |
| HC-SR04 ECHO | ECHO → 2.2 kΩ → **D8**, D8 → 3.3 kΩ → GND (5 V echo divided to ≈3.0 V) |
| HC-SR04 VCC / GND | 5 V and GND (**the sensor must be powered**: an unpowered sensor reports `no_echo` on every sample) |
| SG90 signal | **D9** (hardware PWM, 1000–2000 µs) |
| SG90 power | stable 5 V supply, GND common with the UNO Q and HC-SR04 |

The pin assignment is the one of the original `radar-app` firmware. The divider values are taken from the original
project's documentation; the physical wiring was not inspected during this work. Pins, geometry and timing are in `sketch/radar_config.h`. The servo angle convention is 0° = straight ahead (+X in ROS),
positive angles counter-clockwise seen from above (+Y). Set `kReverseServo = true` if your mount turns the other way.

## 2. Software architecture

```text
Arduino UNO Q
  STM32 firmware (C++, Arduino/Zephyr)      sketch/sketch.ino          servo sweep + HC-SR04, 11 samples / scan
          |  Arduino Router Bridge (MessagePack RPC over the internal UART)
          v
  App Lab processing (Python 3.13)           python/main.py, scan_assembler.py, stream_server.py
          |  Wi-Fi / WebSocket ws://<board-ip>:8765/radar, JSON schema radar-ros2.scan v1
          v
External PC: WSL2 Ubuntu 24.04, ROS 2 Jazzy (DDS stays on localhost)
  radar_ws_receiver (C++17, rclcpp, Boost.Beast + Boost.JSON)   -> /scan, /radar/scan_info,
          |                                                        /radar/connection_status, /diagnostics, /tf_static
          v
  obstacle_monitor (C++17, rclcpp)
          +-- risk classification (SAFE / WARNING / DANGER / UNKNOWN, hysteresis)
          +-- approach detection (same direction, consecutive scans)
          +-- ten-scan history
          +-- marker generation -> /radar/markers
          +-- CSV logging (background thread)
          v
  RViz2 (rviz/radar.rviz)
```

DDS path (§11), same firmware, can run at the same time as the App:

```text
STM32 firmware --(Router: urs_radar_scan / urs_radar_read, PROJECT01 polling RPC)--> radar_node (C++17, rclcpp,
UNO Q Linux, Docker, host network) --Wi-Fi/DDS: /scan, /radar/scan_info, /radar/connection_status, /tf_static-->
PC: obstacle_monitor (C++17) -> markers, alerts, CSV -> RViz2
```

- The **MCU scans by itself** from `setup()`. It never waits for Linux or for a PC, so a PC disconnect
  never stops the sensor. The Linux side only relays.
- Each scan always has **11 slots**. Invalid samples carry a `failure_reason` (`no_echo`, `echo_timeout`,
  `too_near`, `too_far`, `echo_stuck_high`, `servo_fault`, `missing`) and are never reported as 0 m.
- **Python is used only on the board (App Lab) and in offline PC tools**: `mock_radar_server` (synthetic scans),
  `replay_radar_server` (recorded scans), the launch file and the tests. The PC's network receiver, `/scan`
  publisher, analysis, markers and CSV are C++.
- WebSocket path: ROS 2 DDS (Data Distribution Service, ROS 2의 통신 미들웨어) is **not** used across Wi-Fi
  (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`), and no Docker or WSL mirrored networking is needed on the PC: the PC
  only opens an outbound TCP connection. The DDS path (§11) needs WSL mirrored networking and firewall rules instead.

## 3. Installation

### 3.1 UNO Q (Arduino App Lab)

The App lives in `~/ArduinoApps/radar-ros2` on the board. In App Lab, open **Radar ROS 2 Stream** and click **Run**.
From a board shell the equivalent is:

```bash
arduino-app-cli app start ~/ArduinoApps/radar-ros2
arduino-app-cli app logs  ~/ArduinoApps/radar-ros2 --follow
```

The first log lines confirm each stage:

```text
Bridge handlers registered: radar_sample, radar_scan_done, radar_heartbeat
WebSocket stream listening on ws://0.0.0.0:8765/radar (health: http://<board-ip>:8765/health)
Firmware OK: protocol v1, 11 samples from -75 deg step 15 deg, range 20-2000 mm, pins TRIG=D7 ECHO=D8 SERVO=D9, servo_ok=True
Scan 2 (mcu 5): 11/11 valid, complete=True, distances_mm=[...]
```

Quick check from any machine on the same Wi-Fi: `curl http://<board-ip>:8765/health`.

### 3.2 External PC (Windows 11 → WSL2 Ubuntu 24.04 → ROS 2 Jazzy)

Copy this App folder (or just `pc/` and `scripts/`) into WSL, e.g. `~/radar-ros2`, then:

```bash
cd ~/radar-ros2
bash scripts/setup_pc.sh --check   # lists missing apt packages only
bash scripts/setup_pc.sh           # installs them (sudo; the ROS 2 repo is added only if Jazzy is absent)
bash scripts/build_pc.sh --clean   # colcon build of pc/ros2_ws; --clean removes build/ install/ log/ first
bash scripts/test_pc.sh            # optional: all automated tests, no hardware needed (~80 s)
```

Required packages: `ros-jazzy-ros-base ros-jazzy-rviz2 libboost-dev libboost-json-dev python3-colcon-common-extensions`
(C++ receiver: Boost.Asio/Beast headers from `libboost-dev`, Boost.JSON from `libboost-json-dev`), plus
`python3-websockets` for the offline mock/replay servers and `python3-pytest python3-yaml` and the ROS test packages
for the tests (see the script). Run `build_pc.sh --clean` once after updating from the Python-receiver version, so that
no stale Python receiver remains in `install/`.

## 4. Startup procedure (one command)

1. UNO Q: click **Run** in App Lab (servo starts sweeping and the stream starts).
2. PC (WSL2 terminal):

```bash
bash scripts/run_pc.sh --host <UNO-Q-IP>      # e.g. --host 192.168.0.194
```

This starts `radar_ws_receiver`, `obstacle_monitor`, CSV logging and RViz2 (via WSLg, Windows Subsystem for Linux
GUI: WSL의 리눅스 GUI 지원). Stop with Ctrl-C (all processes exit cleanly within a fraction of a second).

Without hardware:

| Command | Data | Shown in RViz2 as |
| --- | --- | --- |
| `bash scripts/run_pc.sh --mock` | synthetic scenario `demo` (target approaches, DANGER, leaves) | `MOCK DATA (not the live sensor)` |
| `bash scripts/run_pc.sh --replay docs/evidence/powered_capture_2_long.json` | 45 **recorded** real scans, original values | `RECORDED REPLAY (not the live sensor)` |

Replay options: `--replay-speed X` (0.1–20, default 1 = recorded timing), `--replay-loop`. Replayed scans keep every
recorded value; only their `session_id` becomes `replay-<recorded session>-<pass>` (also in the CSV).
Other options: `--no-rviz`, `--csv-dir DIR`, `--port N`, `--scenario NAME`, `--faults LIST`.

## 5. Network configuration

- Board and PC must be on a network where the PC can open TCP to `<board-ip>:8765` (no guest-Wi-Fi client isolation).
  Find the board IP with `hostname -I` on the board or in App Lab's network settings.
- WSL2 default NAT networking works because the PC connects **out** to the board. Mirrored mode is not required.
- Windows firewall does not block outbound connections by default. If `run_pc.sh` warns `cannot reach`, test with
  `curl http://<board-ip>:8765/health` from WSL and from PowerShell.
- The board IP can also be set permanently in `pc/ros2_ws/src/radar_ros2_pc/config/radar_pc.yaml` (`board_host`).

## 6. ROS 2 topics

QoS (Quality of Service, 토픽 통신 품질 정책: 신뢰성/내구성/깊이). Unchanged from the Python version except `/tf_static` (new).

| Topic | Type | QoS | Publisher | Content |
| --- | --- | --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | SensorDataQoS: Best Effort, Volatile, depth 5 | radar_ws_receiver | 11 ranges, frame `radar_link`, angle_min −75°, increment 15° (index 0 = −75°, 5 = 0°, 10 = +75°). Invalid: `+inf` (no reflection in range), `-inf` (too near), `NaN` (no usable measurement) |
| `/radar/scan_info` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable, depth 50 | radar_ws_receiver | scan_id, session, complete flag, per-slot failure reasons, raw mm, echo µs, `server` (same stamp as `/scan`) |
| `/radar/connection_status` | `std_msgs/msg/String` | Reliable, Transient Local, depth 1 | radar_ws_receiver | `CONNECTING` / `CONNECTED` / `DISCONNECTED` |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable, depth 10 | radar_ws_receiver | 1 Hz receiver health and counters (`rejected`, `connects`, `data_timeouts`, `ws_pongs_received`, `hello_compatible`, `implementation`, …) |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Reliable, Transient Local | radar_ws_receiver | identity `base_link → radar_link` (launch argument `tf_parent_frame`, `''` = off), so RViz2's Fixed Frame exists |
| `/radar/markers` | `visualization_msgs/msg/MarkerArray` | Reliable, depth 10 | obstacle_monitor | guides, current points, 10-scan history, nearest ring, approach arrow, status text |
| `/radar/obstacle_alert` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | obstacle_monitor | risk, min distance and angle, approach state, angle, distance change |
| `/radar/risk_level` | `std_msgs/msg/String` | Reliable | obstacle_monitor | `SAFE` / `WARNING` / `DANGER` / `UNKNOWN` |
| `/radar/approach_status` | `std_msgs/msg/String` | Reliable | obstacle_monitor | `APPROACHING` / `NOT_APPROACHING` / `UNKNOWN` |
| `/radar/min_distance` | `std_msgs/msg/Float32` | Reliable | obstacle_monitor | minimum valid distance (m), `NaN` if none |

Risk defaults: DANGER ≤ 0.50 m, WARNING ≤ 1.00 m, else SAFE; UNKNOWN if no valid sample; 0.05 m hysteresis.
Approach: at least 2 consecutive scan-to-scan decreases ≥ 0.05 m in the same direction. All parameters are in `config/radar_pc.yaml`.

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

If data stops for 3.5 s or the link drops, all data markers are deleted and the status shows `UNKNOWN NO DATA` with
the reason and the link state. The diagnostic displays "raw /scan (Best Effort)" and "radar_link axes" are in the
config but disabled (no double rendering). Faint sensor-to-point rays for valid samples can be enabled with the
`obstacle_monitor` parameter `show_diagnostic_rays: true`.

The status text is world-fixed (RViz2 has no built-in screen overlay) and laid out word by word for the default
view, because RViz2 draws each space of a text marker about 0.5 m wide. If you rotate the view (left-drag in
TopDownOrtho), restore it with **File → Recent Configs → radar.rviz** (answer "No" to saving) or restart `run_pc.sh`. Data arrive with the scan rate (~0.76 Hz); RViz2 only re-renders
at 30 fps.

Manual start: `ros2 run rviz2 rviz2 -d $(ros2 pkg prefix radar_ros2_pc)/share/radar_ros2_pc/rviz/radar.rviz`.
Screenshots (mock and recorded data): `docs/evidence/rviz/`.

## 8. CSV logging

Files are written by `obstacle_monitor` to `pc/data/` (default of `run_pc.sh`, or `--csv-dir`):
`radar_raw_<YYYYmmdd-HHMMSS>.csv` (one row per sample) and `radar_summary_<...>.csv` (one row per scan, plus
`data_expired` event rows). Every run creates new files (exclusive create, `_1`, `_2` suffixes on collision). Previous
measurements are never overwritten. Writing runs on a background thread. Invalid distances are empty cells, never `0`.
Mock and replay runs are recognizable by their `session_id` (`mock-…`, `replay-…`).
Column definitions: [docs/PROJECT_REPORT.md §13](docs/PROJECT_REPORT.md#13-csv-logging).

## 9. Testing

| Where | Command | What |
| --- | --- | --- |
| PC | `bash scripts/test_pc.sh` | 13 suites: C++ gtest (schema golden master vs. the original Python validator, WebSocket client, receiver node, analysis, CSV, markers), pytest (mock/replay tools, RViz config), 5 launch integration tests (mock pipeline, disconnect/reconnect, recorded-data replay, the one-command launch file, `mode:=dds`) |
| PC | `bash scripts/test_dds.sh` | DDS path without hardware: board package tests (PROJECT01 tests, URS RPC compatibility judged by PROJECT01's own validator, 45 recorded scans through the emulated firmware) and board `radar_node` → UDP-only DDS → PC `obstacle_monitor` |
| UNO Q | `bash scripts/board_ros2.sh test` | builds the board image with the same board tests inside (CTest) |
| UNO Q | `bash scripts/test_board.sh` | 15 board-side tests of the scan assembler and WebSocket server (App Lab runtime image) |
| UNO Q | `bash scripts/capture_live.sh --scans 10` | records N consecutive live scans from the running App and prints per-angle distances, validity and timing |
| UNO Q | `bash scripts/verify_pc_on_board.sh test\|run ...` | verification only: runs the PC scripts on the board in a Jazzy arm64 container |

## 10. Troubleshooting

| Symptom | Cause / action |
| --- | --- |
| Every sample `no_echo` | ECHO never rises: HC-SR04 not powered, TRIG (D7) or ECHO (D8) wire open, divider wrong. Check 5 V at the sensor VCC pin. |
| Many `echo_timeout` | Nothing reflects within 2 m in that direction (normal for open space), or soft/angled surfaces. |
| `echo_stuck_high` | ECHO still high at the next trigger: sensor clone with very long echo hold, or ECHO shorted high. |
| `servo_fault` in all slots / log `SERVO FAULT` | servo attach failed on D9. Check the sketch and servo power. |
| Board log `No data from the MCU for more than 5 s` | sketch not running or Bridge names mismatch. `arduino-app-cli monitor`, restart the App. |
| PC `Cannot connect to ws://...` | App not running, wrong IP, different network, Wi-Fi isolation. `curl http://<ip>:8765/health`. |
| PC `Rejected message (...)` | schema problems are listed by reason (`sample_count`, `angle_mismatch`, `geometry_mismatch`, `duplicate_scan_id`...). Firmware and PC geometry must match (11 samples, −75°, 15°). |
| `... requesting incompatible QoS ... RELIABILITY` in the receiver log | some subscriber asks for Reliable `/scan`. Set that subscriber (e.g. an RViz LaserScan display) to Best Effort. The publisher stays Best Effort. |
| RViz shows nothing | Fixed Frame must be `radar_link`. A `/scan` display must be Best Effort. Check `ros2 topic hz /scan`. |
| RViz `Global Status: Warn` (Fixed Frame) | no TF for `radar_link`: start via `run_pc.sh` / the launch file (publishes `base_link → radar_link`), or keep `tf_parent_frame` non-empty. |
| Status words in RViz in the wrong order | the view was rotated: reload `radar.rviz` (File → Recent Configs) without saving. |
| Topics not visible from another terminal | run that terminal with the same `ROS_DOMAIN_ID` and `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. |
| Sketch acts stale after edits | `arduino-app-cli app clean-cache user:radar-ros2 --force`, then restart. |
| DDS: PC sees no `/scan` | WSL2 still in NAT mode (`run_pc.sh --dds` warns), Windows/Hyper-V firewall blocks UDP, Public network profile, different `ROS_DOMAIN_ID`, Wi-Fi blocks multicast (`--peer <UNO-Q-IP>` on the PC and `ROS_STATIC_PEERS=<PC-IP>` on the board). |
| DDS: `check-firmware` fails | the App still runs the old sketch: press **Run** in App Lab once to flash the sketch with URS RPC. |
| DDS: two `/scan` publishers or TF warnings | the WebSocket receiver (`run_pc.sh --host`) runs in the same domain as the board node: use one PC path at a time, or different `ROS_DOMAIN_ID`s. |

## 11. DDS path: `/scan` published on the UNO Q

The board's own Linux runs PROJECT01's C++ `radar_node` in Docker (`board/`, image `radar-ros2-board:jazzy`; an
existing PROJECT01 image is not touched). It polls the MCU through `/var/run/arduino-router.sock` with PROJECT01's
URS RPC, which the sketch now serves next to its notifications ([PROTOCOL.md §4](docs/PROTOCOL.md)), and publishes
`/scan` (Best Effort, frame `radar_link`, invalid slots NaN), `/tf_static` (`radar_base → radar_link`),
`/radar/scan_info` and `/radar/connection_status`. The PC runs only `obstacle_monitor` and RViz2.

**One-time preparation (user actions, not done by the scripts):**

1. UNO Q: open the App in App Lab and press **Run** once, so the sketch with URS RPC is flashed. The WebSocket stream keeps working.
2. UNO Q: Docker Compose must be available (as for PROJECT01), and the App folder `~/ArduinoApps/radar-ros2` must contain this version (`board/`, `sketch/urs_*.hpp`).
3. PC (Windows 11): WSL mirrored networking. `%UserProfile%\.wslconfig`:
   ```ini
   [wsl2]
   networkingMode=mirrored
   ```
   then `wsl --shutdown` in PowerShell and reopen the WSL terminal.
4. PC: allow inbound UDP for DDS through the Windows and Hyper-V firewalls. A network marked **Public** blocks
   unsolicited inbound traffic; a Private profile or explicit rules are needed.

**Run:**

```bash
# UNO Q (App running), from the App folder
bash scripts/board_ros2.sh build
bash scripts/board_ros2.sh check-router        # "Router socket RPC OK"
bash scripts/board_ros2.sh check-firmware      # "Firmware RPC OK: 150 deg / 15 deg / 11 samples"
bash scripts/board_ros2.sh run --ros-args -p csv_path:=/data/radar.csv

# PC (WSL2, mirrored networking)
bash scripts/run_pc.sh --dds                   # add --peer 192.168.0.194 if multicast discovery is blocked
```

Both sides default to `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.
In DDS mode the PC's NO DATA timeout is 4.5 s (one lost Best Effort scan is tolerated). Without hardware:
`bash scripts/board_ros2.sh mock` on the board, or `bash scripts/test_dds.sh` on the PC.

Differences from the WebSocket path: `/scan` invalid slots are all NaN and the CSV `failure_reason` is `invalid`
(the URS RPC carries only valid/invalid; the detailed reasons stay in the WebSocket path and the App's logs); the
CSV `session_id` is `board-<UTC>` and `scan_id` is the node's request id; `/scan` is stamped with the board's
clock (keep NTP on both machines); the link status describes the node ↔ MCU link, so a lost Wi-Fi link shows up as
`NO DATA` after the timeout.
