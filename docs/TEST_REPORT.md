# radar-ros2 test report

Date: 2026-12-01. Board: Arduino UNO Q (`arduino,imola`), Debian, arduino-app-cli 0.14.1, App Lab runtime
`python-apps-base:0.13.2` (Python 3.13.18, websockets 17.3), Zephyr core 1.0.0, Arduino_RouterBridge 0.4.4.

Status vocabulary: **IMPLEMENTED**, **BUILD VERIFIED**, **MOCK VERIFIED**, **HARDWARE VERIFIED**,
**NETWORK VERIFIED**, **GUI VERIFIED**, **NOT TESTED**, **FAILED**. Only things that were actually executed are marked verified.

> **Current state: §10–§11, DDS only.** The WebSocket path and the tools of §1–§9 that belonged to it
> (`test_board.sh`, `capture_live.sh`, `verify_pc_on_board.sh`, `test_dds.sh`, the PC receiver and its tests) were
> removed. Their results below stay as the record of what was run at the time. **The DDS path was verified with the
> real board and Wi-Fi on 2026-12-04** (§10.3; hand-direction and App stop/start checks still open) and in survey
> mode on 2026-12-07 (§11).

> Sections 1–7 are the results of the **original** implementation (Python receiver), kept unchanged as the record of
> the live hardware session. **Section 8** covers the C++ migration and RViz2 redesign of the same day; it was verified
> with builds, mock data, recorded hardware data and RViz2 under WSLg only. **LIVE HARDWARE NOT RETESTED** after the
> migration (sensor and servo powered off, board not contacted).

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

## 8. Stage G: C++ migration and RViz2 redesign (2026-12-01)

Environment: the user's PC, Windows 11 → WSL2 **Ubuntu 24.04.5 LTS x86_64**, ROS 2 Jazzy (`ros-jazzy-desktop`),
GCC 13.3, CMake 3.28, Boost 1.83, Python 3.12.3, `python3-websockets` 10.4, WSLg display. Branch
`feature/cpp-receiver-rviz-redesign` from `bd16a02`. **HC-SR04 and SG90 powered off for the whole stage; no command
was sent to the UNO Q** (the "live mode" checks used `--host 127.0.0.1` with an unused port).

Stage vocabulary: **IMPLEMENTED**, **BUILD VERIFIED**, **MOCK VERIFIED**, **RECORDED-DATA VERIFIED**,
**GUI VERIFIED**, **LIVE HARDWARE NOT RETESTED**, **FAILED**.

### 8.1 Baseline before any change

`bash scripts/test_pc.sh` on the original code: 6/6 suites passed, 51 CTest results
(`docs/evidence/migration/baseline_python_receiver_test_pc.log`). The original Python validator was then recorded as a
golden master (`test/fixtures/schema_golden_python_v1.json`, 65 cases / 150 messages, generator
`docs/evidence/migration/gen_schema_golden_from_python.py`).

### 8.2 Build: **BUILD VERIFIED**

| Command | Result |
| --- | --- |
| `bash scripts/setup_pc.sh --check` | all required packages installed (incl. `libboost-dev`, `libboost-json-dev`) |
| `bash scripts/build_pc.sh --clean` | OK, **0 warnings** with `-Wall -Wextra -Wpedantic` |
| `file install/radar_ros2_pc/lib/radar_ros2_pc/*` | `radar_ws_receiver`, `obstacle_monitor`: ELF 64-bit x86-64 (C++); `mock_radar_server`, `replay_radar_server`: Python scripts (offline tools); no `ws_receiver.py` left in `install/` |

### 8.3 Automated tests: `bash scripts/test_pc.sh` → **12/12 suites, 110/110 test cases, 0 failures**

colcon's summary line reports "122 tests, 0 errors, 0 failures" (it also counts the CTest wrappers). Per-suite counts
(`docs/evidence/migration/cpp_test_pc_summary.txt`, XML in `docs/evidence/pc_test_results_cpp/`):

| Suite | Kind | Cases | Subject |
| --- | --- | --- | --- |
| `test_scan_schema` | C++ gtest | 15 | golden master vs. the original Python validator (150 messages, incl. 55 real scans), geometry, mm → m, REP 117, duplicates, ordering, incomplete, malformed JSON, schema version, hello, formatting |
| `test_ws_client` | C++ gtest | 16 | Boost.Beast client against an in-process server: connect, order, data/connect timeouts, bounded back-off, reconnect, ping/pong, size limit, bounded stop in every phase, thread/fd leaks |
| `test_receiver_node` | C++ gtest | 11 | `RadarWsReceiver` over real DDS: `/scan` contract, scan_info join, endpoint QoS, connection status incl. late joiner, reconnection, rejections + diagnostics, timeouts, stop, parameters, static TF, conversion |
| `test_marker_builder` | C++ gtest | 14 | visualization rules (below) |
| `test_obstacle_analysis` | C++ gtest | 13 | unchanged analysis tests |
| `test_csv_writer` | C++ gtest | 5 | unchanged CSV tests |
| `test_mock_scenarios` | pytest | 19 | mock/board field parity, replay tool (unchanged samples, labels, bounded timing, fixture = evidence copy) |
| `test_rviz_config` | pytest | 3 | `radar.rviz`: frame, forward-up angle, fan fits the window, default displays, no double rendering |
| `test_pipeline` | launch | 5 | mock → **C++** receiver → `/scan` → monitor → markers/alerts/CSV; ELF check; endpoint QoS; current points = `/scan` ranges |
| `test_reconnect` | launch | 3 | server outage → DISCONNECTED, DELETEALL, `data_expired` CSV row → reconnection → scans again |
| `test_replay` | launch | 3 | 10 recorded powered scans → C++ pipeline → `/scan`, markers and CSV hold the recorded values; labeled replay |
| `test_launch_file` | launch | 3 | the one-command `radar_pc.launch.py mode:=mock`: nodes, `/scan`, markers, identity static TF, clean exit |

Required receiver tests:

| # | Case | Evidence (test names) | Status |
| --- | --- | --- | --- |
| 1 | Valid WebSocket connection | `WsClient.ConnectsAndDeliversMessagesInOrder`, `ReceiverNode.PublishesValidScanWithContract` | MOCK VERIFIED |
| 2 | Hello validation | `Schema.HelloValidation`, `ReceiverNode.IncompatibleHelloIsReported` | MOCK VERIFIED |
| 3 | Valid scan publication | `ReceiverNode.PublishesValidScanWithContract`, `test_pipeline` | MOCK VERIFIED |
| 4 | Exactly 11 slots | `Schema.GeometryIndexOrderAndMetres`, `test_pipeline`, `test_replay` | MOCK + RECORDED-DATA VERIFIED |
| 5 | Angle ordering (0 = −75°, 5 = 0°, 10 = +75°) | `Schema.GeometryIndexOrderAndMetres`, `ReceiverNode.PublishesValidScanWithContract`, `Schema.GeometryMustMatchExpectedFan` | MOCK VERIFIED |
| 6 | mm → m | `SchemaGolden.*`, `Schema.GeometryIndexOrderAndMetres`, `test_replay` (float32-exact on real scans) | MOCK + RECORDED-DATA VERIFIED |
| 7 | Invalid-distance encoding | `Schema.InvalidDistanceEncoding`, golden cases `invalid_reasons_encoding`, `valid_true_*` | MOCK VERIFIED |
| 8 | Duplicate scan rejection | `Schema.DuplicateAndStaleScanIdsPerSession`, `ReceiverNode.RejectionsAndDiagnostics`, `test_pipeline` | MOCK VERIFIED |
| 9 | Out-of-order samples | `Schema.OutOfOrderSamplesReordered`, golden `fault_out_of_order`, `test_pipeline` | MOCK VERIFIED |
| 10 | Incomplete scans | `Schema.IncompleteScans` (short scan rejected `sample_count`; board-flagged `complete:false` accepted, slots NaN, as before), `test_pipeline` CSV `missing` | MOCK VERIFIED |
| 11 | Malformed JSON | `Schema.MalformedJson`, `ReceiverNode.RejectionsAndDiagnostics` (`bad_json`) | MOCK VERIFIED |
| 12 | Invalid schema version | `Schema.SchemaVersion`, `ReceiverNode.RejectionsAndDiagnostics` | MOCK VERIFIED |
| 13 | Reconnection | `WsClient.ReconnectsAfterServerDrop`, `WsClient.RefusedConnectionRetriesWithBoundedBackoff` (0.1 → 0.2 → 0.4 s cap), `ReceiverNode.ConnectionStatusAndReconnection`, `test_reconnect` | MOCK VERIFIED |
| 14 | Connection timeout | `WsClient.ConnectTimeoutOnUnresponsiveServer`, `ReceiverNode.ConnectTimeoutKeepsRetrying` | MOCK VERIFIED |
| 15 | Data timeout | `WsClient.DataTimeoutClosesAndReconnects`, `WsClient.RegularMessagesPreventDataTimeout`, `ReceiverNode.DataTimeoutReconnects` | MOCK VERIFIED |
| 16 | Clean shutdown | `WsClient.StopIsBounded*` (connected, peer never answers close, connecting, back-off), `ReceiverNode.StopIsCleanAndBounded`, launch exit codes, Ctrl-C measurement §8.7 | MOCK VERIFIED |
| 17 | Thread safety, resource cleanup | `WsClient.NoThreadOrDescriptorLeaksAcrossCycles`, `WsClient.ThrowingConsumerDoesNotStopTheNetworkThread`, TSan 0 races, ASan clean (§8.7) | MOCK VERIFIED |
| 18 | QoS | `ReceiverNode.EndpointQos`, `test_pipeline.test_endpoint_qos`, §8.4 | MOCK VERIFIED |
| 19 | Connection status | `ReceiverNode.ConnectionStatusAndReconnection` (incl. late transient-local joiner), `test_reconnect` | MOCK VERIFIED |
| 20 | Receiver diagnostics | `ReceiverNode.RejectionsAndDiagnostics`, `ReceiverNode.DataTimeoutReconnects`, `ReceiverNode.ConnectTimeoutKeepsRetrying` | MOCK VERIFIED |

Also: ping/pong (`WsClient.AnswersServerPings`, `WsClient.SendsKeepAlivePingsWhenIdle`), bounded message size
(`WsClient.OversizedMessageDropsConnectionAndIsNotDelivered`), parameter validation (`ReceiverParams.*`).

Visualization tests:

| Requirement | Evidence |
| --- | --- |
| Points at measured positions, nothing artificial | `Markers.CurrentPointsAreExactlyTheValidMeasurements`, `Markers.NoArtificialMeasurements`; `test_pipeline` and `test_replay` compare every current point with the `/scan` of the same stamp |
| Invalid samples excluded | `Markers.CurrentPointsAreExactlyTheValidMeasurements` (±inf, NaN, out of range), `Markers.DiagnosticRaysOffByDefaultAndFaintWhenEnabled` |
| Nearest obstacle | `Markers.NearestIsASmallRiskColoredRing` (position, 0.08 m, risk color) |
| Exactly 10 cycles, fading, deletion | `Markers.HistoryKeepsTenCyclesAndFades`, `Markers.UnusedAndResetHistorySlotsAreDeleted`, `Analysis.HistoryKeepsTenScans` |
| Risk colors, neutral history | `Markers.RiskColors`, `Markers.HistoryIsNeutralNotRiskColored` |
| Approach arrow | `Markers.ApproachArrowLifecycle` (direction, outside the data area, removed when not approaching) |
| Timeout, no stale labels | `Markers.ExpiredMarkersClearEverything`, `Markers.StatusTextLayout` (every id ADD or DELETE), `test_reconnect` |
| Camera / config / no duplicate rendering | `test_rviz_config` (3), `test_pipeline` (no `rays` namespace), GUI §8.5 |

Failures found while testing, and what was done (all fixed before the final run):

| Found by | Problem | Kind | Fix |
| --- | --- | --- | --- |
| `Markers.StatusLines` | status showed `@ -0 deg` (index 5 computes to −1e-8 rad) | defect (cosmetic) | rounding normalizes −0 |
| `Markers.SourceLabel…` | dangling pointer into a temporary `MarkerArray` | test bug | test fixed |
| `ReceiverNode.ConnectionStatus…` | expected the first state CONNECTING; a depth-1 transient-local late joiner correctly gets only the latest state | test bug | expectation fixed |
| `test_replay` | first replay frame could be drawn before its `scan_info` → no label | defect | monitor publishes the label as soon as it is known |
| GUI smoke test | text markers: every space ~0.5 m wide → words scattered (the old "long text" problem) | RViz2 limitation | word-by-word layout |
| GUI smoke test | `Global Status: Warn` (no TF for `radar_link`) | config gap | identity static TF from the receiver |
| GUI smoke test | old config `Angle: 1.5708` shows +X **down** | old defect | `Angle: -1.5708` |
| Ctrl-C measurement | mock/replay servers took ≥ 10 s or exited −2 on the double SIGINT of a terminal Ctrl-C | defect (offline tools) | `close_timeout=1`, single signal handling (`offline_server.py`) |
| `test_launch_file` | expected the mock server in the ROS node list (it is not a ROS node) | test bug | expectation fixed |
| `test_receiver_node` (timeout) | harness called `executor->cancel()` before `spin()` started → spin forever | test bug | flag-driven `spin_once` loop |

### 8.4 QoS investigation (incompatible RELIABILITY warning)

Graph with `run_pc.sh --mock`, `ros2 topic info -v --no-daemon` (`docs/evidence/migration/qos_investigation.txt`):
`/scan` publisher `radar_ws_receiver` BEST_EFFORT/VOLATILE, subscriber `obstacle_monitor` BEST_EFFORT;
`/radar/scan_info` RELIABLE ↔ RELIABLE; `/radar/connection_status` RELIABLE + TRANSIENT_LOCAL on both sides;
`/radar/markers` RELIABLE ↔ RViz2 RELIABLE. Experiments:

| Subscriber added | Data | Warning |
| --- | --- | --- |
| `ros2 topic echo --once /scan` (default) | received | none |
| `ros2 topic hz /scan` | received | none |
| RViz2 with the shipped `radar.rviz` (LaserScan display Best Effort, enabled for the test) | received | none |
| `ros2 topic echo --qos-reliability reliable /scan` | **none** | subscriber: `New publisher discovered on topic '/scan', offering incompatible QoS ... Last incompatible policy: RELIABILITY`; publisher (`radar_ws_receiver`): `New subscription discovered on topic '/scan', requesting incompatible QoS. No messages will be sent to it. Last incompatible policy: RELIABILITY_QOS_POLICY` |
| RViz2 LaserScan display set to Reliable (the RViz2 default for a display added with "Add → By topic") | **none** | same warning in RViz2 and in the receiver |

Conclusion: the warning is produced by a **Reliable subscriber to the Best Effort `/scan`**, and is printed on both
sides, so it can appear in the receiver's console even though the publisher is correct. The publisher stays
SensorDataQoS (changing it to Reliable would not help Best Effort consumers and is wrong for sensor data). The
shipped config is compatible and produced no QoS warning in any GUI run. Which subscriber caused the warning in the
earlier live session cannot be determined after the fact (its log is not in the repository); the reproduction above
shows the two plausible sources.

### 8.5 GUI verification (RViz2 under WSLg): **GUI VERIFIED** (screenshots, not interactive)

`bash scripts/run_pc.sh --mock` and `--replay docs/evidence/powered_capture_2_long.json`, RViz2 window captured
with ImageMagick `import` (`docs/evidence/rviz/`). Checked on the screenshots: forward up, sensor lower centre, the
whole fan and the approach arrow visible; small cyan current points; faint, smaller history; risk-colored ring;
compact readable status lines; `MOCK DATA` / `RECORDED REPLAY (not the live sensor)` label; `Global Status: Ok`;
30 fps. The previous config rendered with +X pointing down (`rviz_OLD_config_forward_points_down.png`). Mouse
interaction (rotate/zoom, enabling displays by click) was not exercised; no GUI automation tool was available.

### 8.6 Recorded-data replay: **RECORDED-DATA VERIFIED**

`replay_radar_server` (Python offline tool) sends the recorded board messages unchanged except `session_id`
(`replay-<recorded session>-<pass>`) and drops capture-tool keys starting with `_`; the evidence files are only read.
`test_replay`: all 10 scans of `powered_capture_1.json` (110/110 valid) reached `/radar/scan_info` with identical
`distance_mm`, `echo_us`, `failure_reasons`, `mcu_scan_id`; every received `/scan` equals `distance_mm / 1000` as
float32; current points equal those ranges; the CSV rows hold the recorded values with `session_id replay-…`.
`run_pc.sh --replay powered_capture_2_long.json` (45 scans) ran with RViz2 (§8.5); the CSV shows e.g. scan 991,
−75°: 1046 mm, echo 6101 µs, as recorded. The golden master additionally covers all 55 recorded scans.

### 8.7 Sanitizers, repeated runs, Ctrl-C (`docs/evidence/migration/sanitizers_and_repeats.txt`, `shutdown_ctrl_c.txt`)

| Check | Result |
| --- | --- |
| ASan + UBSan build (separate build dir outside the repo), all C++ suites; leak check on for the non-ROS suites | all passed, **no reports** |
| TSan build, `test_ws_client` | with default ASLR TSan aborts with `unexpected memory mapping` (GCC 13 TSan runtime vs. kernel ASLR, no test runs); with `setarch -R`: 3 runs × 16/16 passed, **0 data races** |
| Repeats | `test_ws_client` ×5 and ×3, `test_receiver_node` ×3: all passed |
| Ctrl-C via `run_pc.sh` (SIGINT to the process group, as a terminal sends it) | `--mock`, `--replay`, live mode to an unused localhost port: exit 0 after 0.15–0.16 s, every process "finished cleanly", nothing left running |

### 8.8 Not verified in this stage: **LIVE HARDWARE NOT RETESTED**

Not done because the sensor and servo were powered off and the board was intentionally left untouched:

- the C++ receiver against the real UNO Q App over Wi-Fi (`run_pc.sh --host 192.168.0.194`);
- real measurements in the redesigned RViz2 view, a physical moving target, the servo sweep;
- the QoS warning of the earlier live session in its original setting.

Procedure to close these (after powering the HC-SR04 and SG90 and pressing **Run** in App Lab):

```bash
curl http://192.168.0.194:8765/health                 # board stream reachable from WSL
cd ~/radar-ros2 && bash scripts/build_pc.sh --clean && bash scripts/test_pc.sh
bash scripts/run_pc.sh --host 192.168.0.194           # RViz2 opens; Ctrl-C to stop
# second WSL terminal (same environment as run_pc.sh):
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash && source ~/radar-ros2/pc/ros2_ws/install/setup.bash
ros2 topic hz /scan                                   # ~0.76 Hz (period ~1.31 s)
ros2 topic echo --once /scan                          # 11 ranges, frame radar_link
ros2 topic echo --once /diagnostics                   # radar/ws_receiver: CONNECTED, implementation C++17 rclcpp
ros2 topic info -v /scan                              # publisher BEST_EFFORT, subscribers BEST_EFFORT
```

Success criteria: the receiver logs `Connected to ws://192.168.0.194:8765/radar` and `Server hello: radar-ros2 (Arduino
UNO Q)`; `/scan` at ~0.76 Hz with 11 slots (−75…+75°), `valid_count` similar to before (e.g. 10–11/11 in a static
room); RViz2 shows no `MOCK`/`REPLAY` label, `Global Status: Ok`, points where the real objects are (a hand
~0.4 m straight ahead → a point just above the sensor on the centre line, red ring, `DANGER`); a hand moved slowly towards the sensor in
one direction → `APPROACHING` and the rim arrow in that direction; stopping the App in App Lab (or losing Wi-Fi)
→ `DISCONNECTED` / `NO DATA` within ~3.5 s, and after **Run** again automatic reconnection without restarting the PC
side (covering the sensor does not stop data: it gives near or invalid readings, never 0 m); a new `pc/data/radar_raw_*.csv` with the real `session_id`; no
`incompatible QoS` warning in the console; Ctrl-C ends everything cleanly.

## 9. Stage H: DDS path, board-side ROS 2 publisher (2026-12-02)

Branch `feature/board-dds-publisher` (from `9fd4da4`). Same PC as §8. **HC-SR04, SG90 and the UNO Q were not
touched; the board did not answer ping during this stage.** PROJECT01 (`Desktop\ROS2_URS`) was only read and
copied; its working tree was left as found.

### 9.1 Investigation (read only)

| Item | Result |
| --- | --- |
| PROJECT01 board publisher | C++ `radar_node`, Docker host network, Router socket, polling RPC `urs_radar_scan`/`urs_radar_read`; external-PC DDS never verified in PROJECT01 |
| PROJECT02 firmware | did not provide those RPCs; the App's Python registers the notification routes; `arduino-router` 0.11.0 contains `Route already exists` |
| PC network | WSL2 NAT (172.31.248.184/20), no `.wslconfig`; Windows 11 23H2 (22631, mirrored mode supported); Ethernet 192.168.0.31/24 = board subnet; profile **Public**; Fast DDS installed, Cyclone not |
| Tools | `arduino-cli` 1.4.1 (Arduino IDE) with `arduino:zephyr` 1.0.0; compiling with the sketch profile made `arduino-cli` download `Arduino_RouterBridge` 0.4.4 into its library cache (local PC change, the board unaffected); Docker Desktop installed but engine stopped |
| Compatibility probe | PROJECT01 `radar_node` (mock) → PROJECT02 `obstacle_monitor` over UDP-only DDS: works (CSV `metadata_missing` before `/radar/scan_info` was added) |

### 9.2 Results: **IMPLEMENTED, BUILD VERIFIED, MOCK + RECORDED-DATA VERIFIED (same host), GUI VERIFIED (same host)**

| Check | Command | Result |
| --- | --- | --- |
| Sketch compiles | `arduino-cli compile --fqbn arduino:zephyr:unoq --warnings all` (copy of `sketch/`, no upload) | OK: 105,792 B flash, 42,960 B RAM; 2 warnings, both in `Arduino_HardwareServo`, identical to the unchanged sketch |
| Board package | `bash scripts/test_dds.sh` (colcon, `-Wall -Wextra -Wpedantic`) | build 0 warnings; **4/4**: `radar_unit`, `radar_mock_pipeline` (PROJECT01), `urs_rpc_unit` (5 groups: probe, servo fault, binding, freeze, no duplicates, stale ID, partial scan, sweep clamp, 32-bit wrap, every status → range 0 / NaN; judged by PROJECT01's `radar::Scan`), `urs_replay_pipeline` |
| Recorded scans through the emulated firmware | `urs_replay_pipeline` (fake router `--urs` = `urs_rpc.hpp` fed with all 45 scans of `powered_capture_2_long.json` at 8×) | 3 runs: **45/45 scans in order, values identical, 6 invalid slots NaN, 45 `scan_info` joined, link CONNECTED**; board CSV 11 rows per scan |
| Board → DDS → PC | `tests/dds/test_board_to_pc.launch.py` (UDPv4 only, SUBNET) | **3/3**: ≥ 40 recorded scans in order at the PC, markers = valid samples, `/scan` Best Effort on both ends, one TF parent (`radar_base`), link CONNECTED; PC CSV holds the recorded values with the board's `scan_id`/`session_id`, no `metadata_missing` |
| PC suite | `bash scripts/test_pc.sh` | **13/13** suites (new `test_launch_dds`: only `obstacle_monitor`, no `/scan` publisher on the PC, timeout 4.5 s); WebSocket path unchanged |
| Docker | `docker compose -f board/docker-compose.yml --profile mock config` | valid; the build context of the Dockerfile reproduced in a temp folder: build + 4/4 tests. **Image build itself NOT TESTED** (engine stopped) |
| GUI | board `radar_node` + fake router → `run_pc.sh --dds` (RViz2) | `Global Status: Ok` (board TF), points, `DANGER 0.44 m`, link CONNECTED, 0 QoS warnings (`docs/evidence/rviz/rviz_dds_board_publisher_recorded.png`; recorded data, same host) |

Fixed during the stage: the request binding first skipped a scan that completed while the previous one was being
read (now: newest unserved scan); the replay checker stopped before the last recorded scan; `warn_if_wsl_nat` took
WSL's DNS tunnel address on `lo` for a LAN address.

### 9.3 Physical verification: **NOT TESTED** (separate item)

Not possible in this stage: flashing the sketch, building the image on the board, and real DDS traffic from the UNO Q
over Wi-Fi to WSL2. Prerequisites (user actions): WSL mirrored networking, DDS UDP allowed in the Windows/Hyper-V
firewall (the profile is Public), App started once with **Run** (flashes the sketch). Then:

```bash
# UNO Q
bash scripts/board_ros2.sh test && bash scripts/board_ros2.sh build
bash scripts/board_ros2.sh check-firmware            # expect: Firmware RPC OK: 150 deg / 15 deg / 11 samples
bash scripts/board_ros2.sh run --ros-args -p csv_path:=/data/radar.csv
# PC
bash scripts/run_pc.sh --dds                         # or --peer 192.168.0.194 if discovery fails
ros2 topic info -v /scan                             # publisher radar_node (BEST_EFFORT), subscriber obstacle_monitor
ros2 topic hz /scan                                  # ~0.76 Hz
```

Success criteria: no NAT warning; `/scan` from `radar_node` at ~0.76 Hz with 11 slots; `scan_info` and link status
CONNECTED in RViz2, `Global Status: Ok`; real objects at the right place (a hand ~0.4 m straight ahead → point just above
the sensor, `DANGER`); the App's WebSocket stream (`curl http://192.168.0.194:8765/health`) still answering at the same
time; PC CSV with `session_id board-…`; Ctrl-C / `docker compose` stop end cleanly. (Superseded by §10.3: the
WebSocket stream no longer exists.)

## 10. Stage I: WebSocket removed, DDS only (2026-12-02)

Branch `feature/dds-only` (from the checkpoint commit `c9e7614`). Same PC as §8/§9 (WSL2 Ubuntu 24.04, ROS 2 Jazzy,
Fast DDS). **HC-SR04, SG90 and the UNO Q were not touched** (sensor and servo off; nothing flashed, started or
configured on the board).

### 10.1 Results: **IMPLEMENTED, BUILD VERIFIED, MOCK + RECORDED-DATA VERIFIED (same host), GUI VERIFIED (same host)**

| Check | Command | Result |
| --- | --- | --- |
| Sketch compiles | `arduino-cli compile --profile default --warnings all` (copy of `sketch/`, no upload) | OK: **101,540 B flash, 41,296 B RAM**; the same 2 warnings, in `Arduino_HardwareServo::writeMicroseconds` |
| Clean build | `bash scripts/build_pc.sh --clean` (both packages, `-Wall -Wextra -Wpedantic`) | OK, **0 warnings** |
| All tests | `bash scripts/test_pc.sh` | **12/12 suites, 58 test cases, 0 failures** (`docs/evidence/dds_only/test_pc_summary.txt`) |
| — board package | CTest | 4/4: `radar_unit`, `radar_mock_pipeline` (PROJECT01), `urs_rpc_unit`, `urs_replay_pipeline` (45 recorded scans through `mcu_sim` at 8×: all in order, values identical, 6 invalid slots NaN, board CSV 11 rows per scan) |
| — `test_launch_mock` | `radar_pc.launch.py source:=mock` (demo ×4) | `radar_node` + `obstacle_monitor` run, no `radar_ws_receiver`; `/scan` geometry, invalid slot NaN; SAFE → `APPROACHING` → `DANGER`; markers equal `/scan`; `MOCK` label; no spaces in text markers; one TF parent `radar_base`; link CONNECTED; endpoint QoS (`/scan` Best Effort from `radar_node`, monitor subscribes Best Effort; link Reliable + Transient Local; `scan_info` and markers Reliable); CSV: `board-mock-` session, invalid = empty + `invalid`, ids increasing and unique, no `metadata_missing` |
| — `test_replay` | `radar_pc.launch.py source:=replay` with `sim/recorded_capture2.urs.txt` (×4), **Fast DDS UDPv4 only, SUBNET** | ≥ 40 of 45 recorded scans at the PC in order with identical values; `scan_info` per scan with the recorded mm and `invalid` markers, `board-replay-` session, `REPLAY` server; markers equal valid samples; `RECORDED` label; one TF parent; PC CSV holds the recorded values |
| — `test_reconnect` | `mcu_sim --drop-after 8 --down-time 4` + `radar_node` (`link_timeout_ms` 1000) + monitor | link `CONNECTED → DISCONNECTED` after ~1 s, monitor `UNKNOWN` + `NO DATA`, no stale points; `radar_node` reconnects by itself (`CONNECTED`), `/scan` resumes; two outage cycles in 16 s |
| — `test_launch_dds` | `radar_pc.launch.py` (default `source:=board`) | only `obstacle_monitor`, no `/scan` publisher on the PC, `scan_timeout_s` 4.5 |
| One-command smoke | `run_pc.sh --mock`, `--replay docs/evidence/powered_capture_1.json` (auto-converted, 10/10 scans, 110 CSV rows, `board-replay-…`), live mode without a board (NAT warning, SUBNET), `--host` (stops with an explanation) | all as expected; Ctrl-C: every process `finished cleanly` |
| GUI | `run_pc.sh --mock` and `--replay docs/evidence/powered_capture_2_long.json` with RViz2 (WSLg) | `Global Status: Ok`, points, 10-scan trail, nearest ring, approach arrow, `DANGER 0.35 m @ +0 deg` / `DANGER 0.41 m @ +60 deg` (left side = +Y, correct), `link CONNECTED`, `MOCK DATA` / `RECORDED REPLAY`; 0 QoS warnings; clean shutdown (`docs/evidence/rviz/rviz_dds_only_mock.png`, `rviz_dds_only_replay.png`) |
| Recorded data unchanged | `scripts/capture_to_urs.py docs/evidence/powered_capture_2_long.json` | identical to the committed `sim/recorded_capture2.urs.txt` (except the generator name in the header) |

Fixed during the stage: `mcu_sim` counted the scans made during an outage towards the next one, so the second
outage began at once (`test_reconnect` failed: no scan after the outage); `capture_to_urs.py` did not accept
single-scan captures; an XML comment with `--` made `package.xml` invalid.

Observation, not reproduced: in the first GUI run one screenshot (mock, ~21 s after start) showed only the static
guides, without points or status text, although the monitor was publishing at that time (risk changes in its log, no
RViz warnings). The screenshots inspected afterwards (two of mock at 16 s and 22 s in a new run, one of replay) were
complete. Cause not determined (possibly a stale WSLg capture).

### 10.2 What the tests do not cover

Only the PC was used. The simulated MCU runs the firmware's `urs_rpc.hpp` but not the sketch's scan state machine,
servo or sensor; the Arduino Router is replaced by `mcu_sim`'s socket; DDS ran over loopback UDP, not Wi-Fi;
WSL2 networking and the Windows firewall were not involved.

### 10.3 Physical verification: **HARDWARE + NETWORK + GUI VERIFIED (2026-12-04)**, two checks open

Done on the UNO Q and the PC (WSL mirrored networking, Hyper-V firewall rule for UDP 7400–7600, profile Public):

| Check | Result |
| --- | --- |
| `board_ros2.sh test` (image build with CTest on the board, arm64) | passed (342 s) |
| `board_ros2.sh check-firmware` | `Firmware RPC OK: 150 deg / 15 deg / 11 samples` |
| `/scan` on the PC over Wi-Fi DDS | 0.80 Hz, 11 slots, from the board; the Reliable topics (`/radar/scan_info`, `/radar/connection_status`, `/tf_static`) received |
| RViz2 live (`docs/evidence/rviz/rviz_live_board_20261204.png`) | `Global Status: Ok`, link `CONNECTED` |
| Duration | 935 scans in about 20 min (PC CSV session `board-20261204T072013Z`), no gap; Ctrl-C ended cleanly |
| `ros2 node list` | the board node is listed as `_NODE_NAME_UNKNOWN_` (cosmetic; topics and data are unaffected) |
| Hand at a known direction → point at the right place | **NOT TESTED** |
| App stopped/started → `DISCONNECTED` / `CONNECTED` without restarting `radar_node` | **NOT TESTED** live (covered by `test_reconnect` with a simulated router) |

Planned procedure, as written before the run. Prerequisites (user actions): WSL mirrored networking, DDS UDP allowed in the Windows/Hyper-V firewall (the profile is
Public), App started once with **Run** (flashes the sketch without notifications). Then:

```bash
# UNO Q, from the App folder
bash scripts/board_ros2.sh test && bash scripts/board_ros2.sh build
bash scripts/board_ros2.sh check-firmware            # expect: Firmware RPC OK: 150 deg / 15 deg / 11 samples
bash scripts/board_ros2.sh run --ros-args -p csv_path:=/data/radar.csv
# PC
bash scripts/run_pc.sh                               # or --peer 192.168.0.194 if discovery fails
ros2 topic info -v /scan                             # publisher radar_node (BEST_EFFORT), subscriber obstacle_monitor
ros2 topic hz /scan                                  # ~0.76 Hz
```

Success criteria: no NAT warning; `/scan` from `radar_node` at ~0.76 Hz with 11 slots; link `CONNECTED` and
`Global Status: Ok` in RViz2; real objects at the right place (a hand ~0.4 m straight ahead → point just above the
sensor, `DANGER`); `arduino-app-cli app logs` shows no Bridge errors; PC CSV with `session_id board-<UTC>`; stopping
the App gives `DISCONNECTED` and starting it again `CONNECTED` without restarting `radar_node`; Ctrl-C /
`docker compose` stop end cleanly.

## 11. Stage J: survey mode live, merge into main (2026-12-07)

### 11.1 Survey mode on the UNO Q: **HARDWARE + NETWORK + GUI VERIFIED**

Sketch with `RADAR_STEP_DEG 3` as a second App (*Radar ROS 2 Survey (3 deg)*), the unchanged board image, PC
`run_pc.sh --survey` over Wi-Fi DDS (domain 0, SUBNET). Details and pictures: [SURVEY_EXPERIMENT.md](SURVEY_EXPERIMENT.md).

| Check | Result |
| --- | --- |
| `board_ros2.sh check-firmware` | `Firmware RPC OK: 150 deg / 3 deg / 51 samples` |
| PC CSV session `board-20261207T044714Z` | 459 scans in 36 min, all with 51 samples, link `CONNECTED`; median period 4.74 s, largest gap 4.76 s (no sweep lost); 95.6 % valid |
| RViz2 | 51 points per sweep (`evidence/survey/rviz_survey_live.png`) after the fix below |
| Fix found live | the default marker lifetime (3 s) is shorter than a survey sweep (4.7 s), so the dots vanished for ~1.7 s of each sweep; `survey:=true` now sets `marker_lifetime_s` 10 s (checked live with four screenshots 1.6 s apart) |
| Sketch compile (Windows arduino-cli, `arduino:zephyr:unoq`) | before the merge: 15 deg 101,596 B flash / 41,352 B RAM, 3 deg 103,188 B / 42,840 B (the flashed survey build), only the 2 known core warnings; final merged sketch (boot message prints the step): 15 deg 102,008 B / 41,480 B, 3 deg 103,596 B / 42,968 B |

Board-side issues met on the way (environment, not code): App Lab link errors (`undefined reference` to core
symbols) from a half-built core cache while the board's disk was 96 % full; fixed by removing unused images and
build cache (88 %) and the App's `.cache`. `board/data` created as root by a direct `docker compose run` made the
node fail with `cannot open CSV`; recreated as the user (always start through `board_ros2.sh`).

### 11.2 Merge into main and automated tests: **BUILD VERIFIED**, local-DDS suites **FAILED (environment)**

`main` = `origin/main` (12 commits: Korean docs and comments, `docs/PROJECT_REPORT02.md`) merged with
`experiment/survey-3deg`. Overlapping hunks take the verified code; non-overlapping Korean comments are kept (main's
changes to code files were checked to be comment-only); the WebSocket files stay deleted; outdated Korean comments
(heartbeat, 11 fixed slots, 3.5 s, "receiver node") were corrected.

`bash scripts/test_pc.sh` on this PC (WSL **mirrored** mode, needed for the live board):
build OK; 58 test cases, **10 failures** in 5 of 12 suites (`radar_mock_pipeline`, `urs_replay_pipeline`,
`test_launch_mock`, `test_replay`, `test_launch_dds`): 0 messages received / node not discovered between local
processes. The unchanged pre-merge commit `0609be9` (12/12 on 2026-12-02 in NAT mode) fails the same suites plus
`test_reconnect` on this PC, so the cause is local DDS under mirrored mode (SURVEY_EXPERIMENT.md, known issue), not
the merge. Evidence: `evidence/final/test_pc_summary_20261207.txt`. To run the full suite green, use WSL NAT mode
or apply the planned fix (dedicated domain with SUBNET discovery and its UDP ports in the Hyper-V rule).
