# radar-ros2 test report

Date: 2026-12-01. Board: Arduino UNO Q (`arduino,imola`), Debian, arduino-app-cli 0.14.1, App Lab runtime
`python-apps-base:0.13.2` (Python 3.13.18, websockets 17.3), Zephyr core 1.0.0, Arduino_RouterBridge 0.4.4.

Status vocabulary: **IMPLEMENTED**, **BUILD VERIFIED**, **MOCK VERIFIED**, **HARDWARE VERIFIED**,
**NETWORK VERIFIED**, **GUI VERIFIED**, **NOT TESTED**, **FAILED**. Only things that were actually executed are marked verified.

> **Where the PC tests ran.** No Windows/WSL2 PC was reachable from this session. The external-PC package was built
> and tested **on the UNO Q** inside a verification-only container `radar-ros2-verify:jazzy`
> (`ros:jazzy-ros-base` arm64, Ubuntu 24.04.5, plus the Ubuntu `python3-websockets` package), using the same
> `scripts/build_pc.sh`, `scripts/test_pc.sh` and `scripts/run_pc.sh` that the PC uses (`scripts/verify_pc_on_board.sh`).
> This is the same distribution and ROS release as the target but a different CPU architecture (arm64 vs x86_64).
> **Nothing has been installed or run on the user's PC.**

## 1. Stage A: static validation

| Check | Command | Result |
| --- | --- | --- |
| App structure / manifest | `arduino-app-cli app details ~/ArduinoApps/radar-ros2`, `app ports` | OK: name, icon, 0 bricks, port 8765 from app.yaml |
| Python syntax (board) | `python3 -m py_compile python/*.py` | OK |
| Python syntax (PC package, tests, launch) | `python3 -m py_compile ...` | OK |
| Shell scripts | `bash -n scripts/*.sh` | OK |
| ROS package configuration | colcon build of `package.xml` / `CMakeLists.txt` | OK (see Stage B) |
| YAML (params, RViz) | loaded by launch (`radar_pc.yaml`); RViz file parsed only when RViz runs | params OK; **RViz config NOT TESTED in RViz** |
| Network schema | `test_scan_schema.py` incl. real board fixtures | OK (17/17) |

## 2. Stage B: build validation

| Item | Command | Result |
| --- | --- | --- |
| MCU firmware | `arduino-cli compile --profile default` (sketch/) | **BUILD VERIFIED**: 98,664 B flash (12 %), 39,924 B RAM (15 %) |
| App Lab release | `arduino-app-cli app build ~/ArduinoApps/radar-ros2 -o <tmp>/release` | **BUILD VERIFIED**: "Release radar-ros-2-stream built for unoq" (3.9 MB) |
| App start | `arduino-app-cli app start ~/ArduinoApps/radar-ros2` | **VERIFIED**: sketch flashed, container started, no missing dependencies |
| ROS 2 package | `bash scripts/verify_pc_on_board.sh build` (= `build_pc.sh`) | **BUILD VERIFIED** on Jazzy arm64, `-Wall -Wextra -Wpedantic`, no warnings in package sources |
| PC launch scripts | `run_pc.sh --mock --no-rviz`, `run_pc.sh --host 192.168.0.194 --no-rviz` | OK after two fixes found by running them (empty `mock_faults:=` launch arg rejected; inherited `ROS_AUTOMATIC_DISCOVERY_RANGE`) |

## 3. Automated tests

### 3.1 Board side: `bash scripts/test_board.sh` → **15/15 OK** (`docs/evidence/board_tests.txt`)

`AssemblerTest`: normal 11-slot scan, invalid reasons and null distance, out-of-order samples, duplicate sample,
lost `scan_done` → incomplete scan, partial-scan timeout, late sample dropped, MCU restart keeps Linux ids monotonic,
bad index and angle mismatch counted, servo fault scan, firmware config decoding.
`StreamServerTest`: hello + latest scan + live scan over a real WebSocket, `/health`, publishing with no or slow
clients stays bounded, port-in-use is reported.

### 3.2 PC side: `bash scripts/test_pc.sh` → **6/6 suites, 45/45 test cases, 0 failures** (`docs/evidence/pc_test_results/*.xml`)

colcon's summary line reports "51 tests, 0 errors, 0 failures" because it also counts the CTest wrapper results.

First run: 2 suites failed. Both causes were real and are fixed:
1. Hysteresis test used `0.55f`, which is 0.5500000119 in float and lies beyond the 0.55 m clearance. The test value was moved inside the boundary (0.545 m). The analysis code was unchanged.
2. The mock's approach phase ended before the receiver connected (ROS start-up on the board takes about 2.5 s). The scenario now repeats every 14 scans.
3. A shutdown race (WebSocket thread publishing after the rclpy context ended) printed a traceback. Publishing is now guarded.

### 3.3 Required mock test cases

| # | Case | Evidence (test names) | Status |
| --- | --- | --- | --- |
| 1 | Normal 11-sample scan | `test_normal_scan_accepted`, `Analysis.AllValidNormalScan`, board `test_normal_scan_has_11_slots` | MOCK VERIFIED |
| 2 | All valid | `test_all_valid`, `Analysis.AllValidNormalScan` | MOCK VERIFIED |
| 3 | Some invalid | `test_some_invalid_rep117_encoding`, `Analysis.SomeInvalidIgnored`, board `test_invalid_samples_have_reason_and_null_distance` | MOCK VERIFIED |
| 4 | All invalid | `test_all_invalid_never_zero`, `Analysis.AllInvalidUnknown` | MOCK VERIFIED |
| 5 | Incorrect sample count | `test_wrong_sample_count_rejected[10]`, `[12]`; pipeline test asserts receiver rejected `sample_count` | MOCK VERIFIED |
| 6 | Out-of-order samples | `test_out_of_order_reordered_by_index`, board `test_out_of_order_samples_are_slotted_by_index`; injected in pipeline | MOCK VERIFIED |
| 7 | Duplicate scan ID | `test_duplicate_and_stale_scan_id_rejected`; pipeline asserts `duplicate_scan_id` rejection and unique ids in CSV | MOCK VERIFIED |
| 8 | Incomplete scan | `test_incomplete_scan_accepted_with_missing_slots`, board lost-`scan_done`/timeout tests; pipeline CSV contains `missing` | MOCK VERIFIED |
| 9 | SAFE threshold | `Analysis.Thresholds` | MOCK VERIFIED |
| 10 | WARNING threshold | `Analysis.Thresholds` | MOCK VERIFIED |
| 11 | DANGER threshold | `Analysis.Thresholds`; pipeline observes `DANGER` | MOCK VERIFIED |
| 12 | UNKNOWN classification | `Analysis.AllInvalidUnknown`, `Markers.NoValidSampleDeletesPointsAndNearest` | MOCK VERIFIED |
| 13 | Risk-state hysteresis | `Analysis.Hysteresis` | MOCK VERIFIED |
| 14 | Approaching obstacle | `Analysis.Approaching`; pipeline observes `APPROACHING` through the network path | MOCK VERIFIED |
| 15 | Stationary obstacle | `Analysis.Stationary` | MOCK VERIFIED |
| 16 | Measurement noise | `Analysis.NoiseAndIsolatedSpikeRejected`, `Analysis.InvalidBreaksApproachRun` | MOCK VERIFIED |
| 17 | Angular mismatch | `test_angle_mismatch_rejected`, `Analysis.GeometryChangeResets`; pipeline asserts `angle_mismatch` rejection | MOCK VERIFIED |
| 18 | Communication disconnection | `test_reconnect` (mock server goes down: `DISCONNECTED`, markers DELETEALL, `data_expired` CSV row), `Analysis.DataGapResets` | MOCK VERIFIED |
| 19 | Automatic reconnection | `test_reconnect`: disconnect at 4.7 s, reconnect at 9.3 s, 20 scans after | MOCK VERIFIED |
| 20 | Oldest history entry removed on 11th scan | `Analysis.HistoryKeepsTenScans`, `Markers.ScanMarkersContent` (9 history + current) | MOCK VERIFIED |
| 21 | CSV output validation | `test_csv_writer` (5), pipeline `test_csv_files`; also real data (§5.3) | MOCK VERIFIED (+ real data) |
| 22 | Marker expiration | `Markers.ExpiredMarkersClearEverything`, marker lifetime 3 s, `test_reconnect` DELETEALL | MOCK VERIFIED (GUI effect NOT TESTED) |
| 23 | ROS 2 pub/sub integration | `test_pipeline.test_end_to_end` (real nodes, real DDS, mock WebSocket) | MOCK VERIFIED |
| 24 | Mock visualization topic | `test_pipeline`: `/radar/markers` with zones, rays, current_points, history, nearest, status | MOCK VERIFIED |

## 4. Stage C: mock integration

`Mock source (WebSocket) → radar_ws_receiver → /scan → obstacle_monitor → markers + alerts + CSV` ran in
`test_pipeline` and `test_reconnect`, and interactively with `run_pc.sh --mock --no-rviz` (demo scenario:
SAFE → APPROACHING → WARNING → DANGER). **MOCK VERIFIED.** The mock produces exactly the field set of the real board
messages (`test_mock_messages_have_exactly_the_board_fields`, compared against a real capture).

## 5. Stage D: actual UNO Q hardware

The App was started once at 11:43:04 UTC with `arduino-app-cli app start` and was **not restarted** for any of
the following measurements (session `20261201T114304Z-1`).

### 5.1 Run 1: HC-SR04 **unpowered** (11:43:04 – ~12:02 UTC)

The user later confirmed that the sensor had no external power during this period.

| Metric | Value |
| --- | --- |
| Scans streamed | ≈ 860 (counter 849 at 12:01:36) |
| Valid samples | **0** |
| `no_echo` samples | 9,459 (ECHO never rose within 6 ms of TRIG) |
| `missing` | 7 (first scan: App started mid-sweep; correctly flagged `complete=false`) |
| Bridge / firmware | `radar_get_config` OK; servo_ok = 1; 11 slots/scan; geometry −75…+75°/15° |

Result: **data path HARDWARE VERIFIED; distance measurement FAILED because the sensor was unpowered.** This matches
the earlier baseline of the original project (Dec 1, 0/110 valid), which could not distinguish failure causes.

### 5.2 Run 2: HC-SR04 **powered** (from ~12:02 UTC, same App session, no restart)

`no_echo` stopped increasing between the 12:01:36 and 12:02:36 counters, and valid distances appeared immediately.

| Capture | Command | Scans | Valid | Invalid | Sweep (ms) | Period (ms) |
| --- | --- | --- | --- | --- | --- | --- |
| A | `scripts/capture_live.sh --scans 10` (`docs/evidence/powered_capture_1.json`) | 10 consecutive (ids 969–978), all complete, 11 slots each | **110/110 (100 %)** | 0 | 861 / 863 / 865 | 1312 / 1315 / 1325 |
| B | `--scans 45` (`powered_capture_2_long.json`) | 45 consecutive (991–1035), all complete | **489/495 (98.8 %)** | 6 `echo_timeout` | 856 / 861 / 872 | 1307 / 1311 / 1315 |
| Board counters 12:02:36 → 12:11:38 | `/health` | 412 | ≈ 4,405/4,532 (97.2 %) | 122 `echo_timeout`, 5 `too_far` | – | – |

Capture A (mm; static scene as far as the data shows):

```text
scan  -75  -60  -45  -30  -15   +0  +15  +30  +45  +60  +75
 969 1058 1059 1042  775  751  759  764  765  768  507  508
 970 1075 1075 1047  808  775  750  746  751  760  834  717
 971 1055 1042  991  979  770  750  750  765  763  441  511
 972 1050 1066 1021  794  765  765  758  762  762  773  507
 973 1061  703 1036  779  766  766  750  762  767  724  498
 ... (10 scans; full table in the evidence file)
per-angle median: -75:1060 -60:1045 -45:1028 -30:792 -15:766 0:754 +15:750 +30:762 +45:763 +60:764 +75:508 mm
```

During capture B the scene was **not static**: values down to 45–92 mm appear in most directions in scan 1018, which
looks like an object held directly at the sensor. Capture B therefore shows the sensor reacting to real changes. It
cannot be used to measure false positives in a static scene.

| Requirement | Status | Evidence |
| --- | --- | --- |
| HC-SR04 produces real measurements | **HARDWARE VERIFIED** (powered) | captures A/B; echo_us × 0.1715 = distance_mm (e.g. 6170 µs → 1058 mm) |
| MCU ↔ Linux data exchange | **HARDWARE VERIFIED** | 14,378 samples over the Bridge, 0 duplicate / bad-index / angle-mismatch / late samples, 0 MCU restarts |
| 11 expected slots per scan | **HARDWARE VERIFIED** | every captured scan has 11 slots, angles −75…+75 step 15 |
| Sample timing | **HARDWARE VERIFIED** | offsets 0, 86, 171, … 858 ms (85 ms ping interval as configured); sweep ≈ 861 ms + 450 ms return = period ≈ 1.31 s |
| Sensor timeout handling | **HARDWARE VERIFIED** | `no_echo` (unpowered), `echo_timeout` and `too_far` observed with real hardware and reported per slot |
| Servo rotates across 150° in 15° steps | **PARTIALLY VERIFIED (indirect)**. Servo attached (`servo_ok=1`), commanded angles −75…+75/15° confirmed in data, and distances are stable for each angle but clearly different between angles (≈1.06 m at −75°, ≈0.75 m at 0°, ≈0.5 m at +75°), which a stationary sensor could not produce. **Visual confirmation of the physical sweep: NOT TESTED** (no camera/observer in this session). |
| Scanning starts when Run is pressed | **VERIFIED via `arduino-app-cli app start`** (the mechanism App Lab's Run uses). Clicking **Run in the App Lab GUI: NOT TESTED** by this session. |
| Data available at the network endpoint | **HARDWARE + NETWORK VERIFIED (same host)** | WebSocket and `/health` reached at `192.168.0.194:8765` (board's Wi-Fi IP) from containers on the board |
| Continues scanning without a PC | **VERIFIED** | scanning continued through 5 client connect/disconnect cycles ("PC client ... disconnected (clients=0); scanning continues") |

## 6. Stage E: external PC network

| Requirement | Status |
| --- | --- |
| PC reaches the UNO Q endpoint over Wi-Fi | **NOT TESTED**: no separate PC was available. The receiver did connect to `ws://192.168.0.194:8765/radar` (the board's Wi-Fi address), but from the board itself, so the traffic never crossed the Wi-Fi link. |
| Receiver connects, real scans arrive, `/scan` publishes real data | **VERIFIED on-board (same host)**: `run_pc.sh --host 192.168.0.194` in the Jazzy container. `ros2 topic info /scan -v`: publisher radar_ws_receiver, subscriber obstacle_monitor, BEST_EFFORT. `ros2 topic hz /scan`: 0.755 Hz (period 1.324–1.325 s). `/radar/obstacle_alert` live (scan_id 1147, WARNING, 0.605 m @ +75°) (`docs/evidence/live_ros_topics_20261201.txt`) |
| Connection-loss handling | **MOCK VERIFIED** (`test_reconnect`). With real hardware, board-side recovery after client disconnects was observed. A Wi-Fi outage between PC and board: **NOT TESTED** |
| WSL2 NAT outbound connection | **NOT TESTED** (design relies only on outbound TCP) |

## 7. Stage F: RViz2

| Requirement | Status |
| --- | --- |
| Live scan display, distance updates, risk colors, history fading, approach with moving target in RViz2 | **NOT TESTED** (RViz2 is not installed in the verification container and no display was available). Marker content (colors, fading alpha, DELETEALL, namespaces) is unit-tested; the on-screen result and the `radar.rviz` view orientation are not. |
| CSV files contain the corresponding records (real data) | **VERIFIED on-board**: `docs/evidence/live_csv/`: 26 scans, 286 raw rows (= 26 × 11), 266 valid, 20 invalid all `echo_timeout` with empty distance; scan ids identical in raw and summary files; risk WARNING 20 / DANGER 6 |
| Approach detection with an actual moving target | **NOT VERIFIED**: the monitor reported `APPROACHING` on real data (e.g. +45°: 1.46 m → 1.09 m over 2 scans) while the scene was changing, but no controlled moving-target experiment with known motion was performed. Some events may be caused by multipath jumps (§16 of the project report). |
