<img width="1919" height="1030" alt="image" src="https://github.com/user-attachments/assets/c8982449-8444-48a4-bca3-f877906895f1" />


# Radar ROS 2 Stream (UNO Q ultrasonic radar → ROS 2 Jazzy / RViz2)

An Arduino UNO Q sweeps an HC-SR04 ultrasonic sensor on an SG90 servo across **−75° … +75° in
15° steps (11 samples per scan)**. Clicking **Run** in Arduino App Lab starts the scanning firmware
and a Linux service that streams every scan as JSON over a **WebSocket on port 8765**. An external
PC (Windows 11 + WSL2 Ubuntu 24.04 + ROS 2 Jazzy) connects to that stream, publishes
`sensor_msgs/LaserScan` on **`/scan`**, analyzes obstacle risk and approach, logs CSV files and shows
everything in **RViz2**, all started with **one command**.

- Detailed design, algorithms and measured results: [docs/PROJECT_REPORT.md](docs/PROJECT_REPORT.md)
- Test evidence (what was actually run, and what was not): [docs/TEST_REPORT.md](docs/TEST_REPORT.md)
- Network message schema: [docs/PROTOCOL.md](docs/PROTOCOL.md)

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

```mermaid
flowchart LR
  subgraph UNOQ["Arduino UNO Q"]
    MCU["STM32 sketch<br/>servo sweep + HC-SR04<br/>sketch/sketch.ino"] -- "Bridge.notify<br/>radar_sample / radar_scan_done / radar_heartbeat" --> PY["Linux Python App<br/>python/main.py<br/>ScanAssembler"]
    PY --> WS["WebSocket server :8765<br/>python/stream_server.py<br/>JSON schema v1 + /health"]
  end
  WS -- "Wi-Fi, outbound TCP from PC" --> RX
  subgraph PC["External PC: WSL2 Ubuntu 24.04, ROS 2 Jazzy (DDS stays on localhost)"]
    RX["radar_ws_receiver (Python)"] -- "/scan LaserScan<br/>/radar/scan_info" --> MON["obstacle_monitor (C++)<br/>risk, approach, 10-scan history"]
    RX -- "/radar/connection_status" --> MON
    MON -- "/radar/markers" --> RV["RViz2"]
    RX -- "/scan" --> RV
    MON --> CSV["radar_raw_*.csv<br/>radar_summary_*.csv"]
    MON -- "/radar/obstacle_alert, /radar/risk_level,<br/>/radar/approach_status, /radar/min_distance" --> ANY["any subscriber"]
  end
```

- The **MCU scans by itself** from `setup()`. It never waits for Linux or for a PC, so a PC disconnect
  never stops the sensor. The Linux side only relays.
- Each scan always has **11 slots**. Invalid samples carry a `failure_reason` (`no_echo`, `echo_timeout`,
  `too_near`, `too_far`, `echo_stuck_high`, `servo_fault`, `missing`) and are never reported as 0 m.
- ROS 2 DDS is **not** used across Wi-Fi. The scripts set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
- No Docker and no WSL mirrored networking are needed on the PC: the PC only opens an outbound TCP connection.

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
bash scripts/setup_pc.sh      # installs missing apt packages (ROS 2 repo is added only if Jazzy is absent)
bash scripts/build_pc.sh      # colcon build of pc/ros2_ws (package radar_ros2_pc)
bash scripts/test_pc.sh       # optional: all automated tests, no hardware needed
```

`setup_pc.sh --check` only lists what is missing. Required packages: `ros-jazzy-ros-base ros-jazzy-rviz2
python3-websockets python3-colcon-common-extensions` plus test tools (see the script).

## 4. Startup procedure (one command)

1. UNO Q: click **Run** in App Lab (servo starts sweeping and the stream starts).
2. PC (WSL2 terminal):

```bash
bash scripts/run_pc.sh --host <UNO-Q-IP>      # e.g. --host 192.168.0.194
```

This starts `radar_ws_receiver`, `obstacle_monitor`, CSV logging and RViz2 (via WSLg). Stop with Ctrl-C.
Without hardware: `bash scripts/run_pc.sh --mock` (scenario `demo`: target approaches, DANGER, leaves).
Other options: `--no-rviz`, `--csv-dir DIR`, `--port N`, `--scenario NAME`, `--faults LIST`.

## 5. Network configuration

- Board and PC must be on a network where the PC can open TCP to `<board-ip>:8765` (no guest-Wi-Fi client isolation).
  Find the board IP with `hostname -I` on the board or in App Lab's network settings.
- WSL2 default NAT networking works because the PC connects **out** to the board. Mirrored mode is not required.
- Windows firewall does not block outbound connections by default. If `run_pc.sh` warns `cannot reach`, test with
  `curl http://<board-ip>:8765/health` from WSL and from PowerShell.
- The board IP can also be set permanently in `pc/ros2_ws/src/radar_ros2_pc/config/radar_pc.yaml` (`board_host`).

## 6. ROS 2 topics

| Topic | Type | QoS | Publisher | Content |
| --- | --- | --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Best Effort | radar_ws_receiver | 11 ranges, frame `radar_link`, angle_min −75°, increment 15°. Invalid: `+inf` (no reflection in range), `-inf` (too near), `NaN` (no usable measurement) |
| `/radar/scan_info` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | radar_ws_receiver | scan_id, session, complete flag, per-slot failure reasons, raw mm, echo µs (same stamp as `/scan`) |
| `/radar/connection_status` | `std_msgs/msg/String` | Reliable, transient local | radar_ws_receiver | `CONNECTING` / `CONNECTED` / `DISCONNECTED` |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | default | radar_ws_receiver | 1 Hz receiver health and counters |
| `/radar/markers` | `visualization_msgs/msg/MarkerArray` | Reliable | obstacle_monitor | zones, rays, current points, 10-scan fading history, nearest point, approach arrow, status text |
| `/radar/obstacle_alert` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | obstacle_monitor | risk, min distance and angle, approach state, angle, distance change |
| `/radar/risk_level` | `std_msgs/msg/String` | Reliable | obstacle_monitor | `SAFE` / `WARNING` / `DANGER` / `UNKNOWN` |
| `/radar/approach_status` | `std_msgs/msg/String` | Reliable | obstacle_monitor | `APPROACHING` / `NOT_APPROACHING` / `UNKNOWN` |
| `/radar/min_distance` | `std_msgs/msg/Float32` | Reliable | obstacle_monitor | minimum valid distance (m), `NaN` if none |

Risk defaults: DANGER ≤ 0.50 m, WARNING ≤ 1.00 m, else SAFE; UNKNOWN if no valid sample; 0.05 m hysteresis.
Approach: at least 2 consecutive scan-to-scan decreases ≥ 0.05 m in the same direction. All parameters are in `config/radar_pc.yaml`.

## 7. RViz2

`run_pc.sh` loads `pc/ros2_ws/src/radar_ros2_pc/rviz/radar.rviz`: Fixed Frame `radar_link`, top-down view,
0.25 m grid, `/scan` (Best Effort) as white squares, `/radar/markers`:

- red/yellow/gray arcs at 0.5 m / 1.0 m / 2.0 m. Points and rays are colored by their own zone (green/yellow/red), invalid directions are faint gray.
- the nearest obstacle is a large sphere in the **current risk color**. Older scans (up to 9 + the current = 10) are blue and fade with age.
- a magenta arrow marks a direction classified `APPROACHING`. The text block shows risk, distance, angle, approach and link state.
- if data stops for 3.5 s or the link drops, all data markers are deleted and the text shows `UNKNOWN NO DATA`.

Manual start: `ros2 run rviz2 rviz2 -d $(ros2 pkg prefix radar_ros2_pc)/share/radar_ros2_pc/rviz/radar.rviz`.

## 8. CSV logging

Files are written by `obstacle_monitor` to `pc/data/` (default of `run_pc.sh`, or `--csv-dir`):
`radar_raw_<YYYYmmdd-HHMMSS>.csv` (one row per sample) and `radar_summary_<...>.csv` (one row per scan, plus
`data_expired` event rows). Every run creates new files (exclusive create, `_1`, `_2` suffixes on collision). Previous
measurements are never overwritten. Writing runs on a background thread. Invalid distances are empty cells, never `0`.
Column definitions: [docs/PROJECT_REPORT.md §13](docs/PROJECT_REPORT.md#13-csv-logging).

## 9. Testing

| Where | Command | What |
| --- | --- | --- |
| PC | `bash scripts/test_pc.sh` | 45 test cases: C++ gtest (analysis, CSV, markers), pytest (schema), 2 launch integration tests (mock → receiver → /scan → monitor → markers/CSV; disconnect/reconnect) |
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
| PC `Rejected message (...)` | schema problems are listed by reason (`sample_count`, `angle_mismatch`, `duplicate_scan_id`...). Firmware and PC geometry must match (11 samples). |
| RViz shows nothing | Fixed Frame must be `radar_link`. `/scan` display reliability must be Best Effort. Check `ros2 topic hz /scan`. |
| Topics not visible from another terminal | run that terminal with the same `ROS_DOMAIN_ID` and `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. |
| Sketch acts stale after edits | `arduino-app-cli app clean-cache user:radar-ros2 --force`, then restart. |
