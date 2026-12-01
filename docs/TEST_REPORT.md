# radar-ros2 시험 보고서

- 날짜: 2026-12-01
- 보드: Arduino UNO Q (`arduino,imola`), Debian, arduino-app-cli 0.14.1
- App Lab 실행 환경: `python-apps-base:0.13.2` (Python 3.13.18, websockets 17.3), Zephyr core 1.0.0, Arduino_RouterBridge 0.4.4

### 상태 표기

| 표기 | 의미 |
| --- | --- |
| **IMPLEMENTED** | 코드 작성 완료 (실행 확인 전) |
| **BUILD VERIFIED** | 빌드 성공 확인 |
| **MOCK VERIFIED** | 가상 데이터(가상 보드)로 동작 확인 |
| **HARDWARE VERIFIED** | 실제 보드·센서로 동작 확인 |
| **NETWORK VERIFIED** | 실제 네트워크 경로로 확인 |
| **GUI VERIFIED** | 실제 화면(RViz2 등)에서 확인 |
| **NOT TESTED** | 시험하지 못함 |
| **FAILED** | 시험했으나 실패 |

**실제로 실행한 것만 "검증됨(VERIFIED)"으로 표시했습니다.** 발표·평가 시 과장된 결과가 섞이지 않도록 하기 위한 원칙입니다.

> **PC 시험을 실행한 위치**
> 이번 작업 중에는 Windows/WSL2 PC에 접근할 수 없었습니다. 그래서 외부 PC용 패키지를 **UNO Q 보드 안의** 검증 전용 컨테이너 `radar-ros2-verify:jazzy` (`ros:jazzy-ros-base` arm64, Ubuntu 24.04.5 + `python3-websockets`)에서 빌드·시험했습니다.
> PC에서 쓰는 것과 **같은** `scripts/build_pc.sh`, `scripts/test_pc.sh`, `scripts/run_pc.sh` 를 사용했습니다 (`scripts/verify_pc_on_board.sh`).
> 운영체제와 ROS 버전은 목표와 같지만 CPU 구조가 다릅니다 (arm64 vs x86_64).
> **사용자 PC에는 아무것도 설치·실행하지 않았습니다.**

### 시험 단계 흐름

```mermaid
flowchart LR
    A["A. 정적 검사<br/>문법·설정"]
    B["B. 빌드<br/>펌웨어·앱·ROS"]
    C["C. 가상 통합<br/>mock 전체 흐름"]
    D["D. 실제 보드<br/>센서·Bridge"]
    E["E. 외부 PC<br/>Wi-Fi 수신"]
    F["F. RViz2<br/>화면 확인"]

    A --> B --> C --> D --> E --> F

    style A fill:#d4edda
    style B fill:#d4edda
    style C fill:#d4edda
    style D fill:#d4edda
    style E fill:#fff3cd
    style F fill:#f8d7da
```

초록 = 완료, 노랑 = 일부 완료(보드 자체 네트워크에서만), 빨강 = 미시험

---

## 1. A단계: 정적 검사

코드를 실행하기 전에 문법·설정 파일 오류를 먼저 걸러 내는 단계입니다.

| 검사 | 명령 | 결과 |
| --- | --- | --- |
| 앱 구조 / 설정 파일 | `arduino-app-cli app details ~/ArduinoApps/radar-ros2`, `app ports` | 정상: 이름, 아이콘, Brick 0개, app.yaml의 포트 8765 |
| Python 문법 (보드) | `python3 -m py_compile python/*.py` | 정상 |
| Python 문법 (PC 패키지, 시험, launch) | `python3 -m py_compile ...` | 정상 |
| 셸 스크립트 | `bash -n scripts/*.sh` | 정상 |
| ROS 패키지 설정 | `package.xml` / `CMakeLists.txt` colcon 빌드 | 정상 (B단계 참고) |
| YAML (파라미터, RViz) | launch가 `radar_pc.yaml` 로드. RViz 파일은 RViz 실행 시에만 해석됨 | 파라미터 정상, **RViz 설정은 RViz에서 NOT TESTED** |
| 네트워크 메시지 형식 | `test_scan_schema.py` (실제 보드 기록 포함) | 정상 (17/17) |

---

## 2. B단계: 빌드 검사

| 항목 | 명령 | 결과 |
| --- | --- | --- |
| MCU 펌웨어 | `arduino-cli compile --profile default` (sketch/) | **BUILD VERIFIED**: 플래시 98,664 B (12 %), RAM 39,924 B (15 %) |
| App Lab 배포본 | `arduino-app-cli app build ~/ArduinoApps/radar-ros2 -o <tmp>/release` | **BUILD VERIFIED**: "Release radar-ros-2-stream built for unoq" (3.9 MB) |
| 앱 시작 | `arduino-app-cli app start ~/ArduinoApps/radar-ros2` | **VERIFIED**: 스케치 기록, 컨테이너 시작, 누락 의존성 없음 |
| ROS 2 패키지 | `bash scripts/verify_pc_on_board.sh build` (= `build_pc.sh`) | **BUILD VERIFIED** (Jazzy arm64, `-Wall -Wextra -Wpedantic`, 패키지 코드 경고 0개) |
| PC 실행 스크립트 | `run_pc.sh --mock --no-rviz`, `run_pc.sh --host 192.168.0.194 --no-rviz` | 실제 실행으로 찾은 문제 2개 수정 후 정상 (아래 참고) |

**실행 스크립트에서 찾은 문제 2개**
1. 고장 옵션을 비워 둔 `mock_faults:=` 인자를 launch가 거부 → 값이 있을 때만 인자를 넘기도록 수정
2. 터미널에 남아 있던 `ROS_AUTOMATIC_DISCOVERY_RANGE` 값이 그대로 이어져 통신 범위가 달라짐 → 스크립트가 항상 `LOCALHOST` 로 다시 설정하도록 수정

---

## 3. 자동 시험

### 3.1 보드: `bash scripts/test_board.sh` → **15/15 통과** (`docs/evidence/board_tests.txt`)

| 시험 묶음 | 확인 내용 |
| --- | --- |
| `AssemblerTest` (스캔 조립기) | 정상 11칸 스캔, 실패 이유와 null 거리, 순서 뒤섞인 측정값, 중복 측정값, `scan_done` 유실 → 불완전 스캔, 부분 스캔 시간 초과, 늦게 온 값 버림, MCU 재시작 시 Linux 번호 계속 증가, 잘못된 칸 번호·각도 불일치 집계, 서보 고장 스캔, 펌웨어 설정 해석 |
| `StreamServerTest` (WebSocket 서버) | 실제 WebSocket으로 hello + 최신 스캔 + 실시간 스캔, `/health`, 접속자가 없거나 느릴 때도 메모리 제한 유지, 포트 충돌 보고 |

### 3.2 PC: `bash scripts/test_pc.sh` → **6개 묶음, 45/45 통과, 실패 0** (`docs/evidence/pc_test_results/*.xml`)

colcon 요약에는 "51 tests, 0 errors, 0 failures" 로 나오는데, CTest 감싸기 결과까지 함께 세기 때문입니다.

**첫 실행에서는 2개 묶음이 실패했습니다.** 원인은 모두 실제 문제였고 수정했습니다.

| # | 문제 | 원인 | 해결 |
| --- | --- | --- | --- |
| 1 | 히스테리시스 시험 실패 | 시험 값 `0.55f` 는 float로 0.5500000119가 되어 0.55 m 경계를 넘어감 | 시험 값을 경계 안쪽(0.545 m)으로 변경. **분석 코드는 변경하지 않음** |
| 2 | 통합 시험에서 접근 상황을 못 봄 | 보드에서 ROS 시작에 약 2.5초 걸려, 수신 노드가 붙기 전에 가상 보드의 접근 구간이 끝나 버림 | 시나리오가 14 스캔마다 반복되도록 변경 |
| 3 | 종료 시 오류 메시지 출력 | ROS 종료 후에도 WebSocket 스레드가 발행을 시도 (종료 경합) | 발행 전 상태를 확인하도록 보호 |

### 3.3 필수 가상 시험 항목 (24개)

| # | 시험 항목 | 증거 (시험 이름) | 상태 |
| --- | --- | --- | --- |
| 1 | 정상 11칸 스캔 | `test_normal_scan_accepted`, `Analysis.AllValidNormalScan`, 보드 `test_normal_scan_has_11_slots` | MOCK VERIFIED |
| 2 | 전부 유효 | `test_all_valid`, `Analysis.AllValidNormalScan` | MOCK VERIFIED |
| 3 | 일부 무효 | `test_some_invalid_rep117_encoding`, `Analysis.SomeInvalidIgnored`, 보드 `test_invalid_samples_have_reason_and_null_distance` | MOCK VERIFIED |
| 4 | 전부 무효 | `test_all_invalid_never_zero`, `Analysis.AllInvalidUnknown` | MOCK VERIFIED |
| 5 | 칸 개수 오류 | `test_wrong_sample_count_rejected[10]`, `[12]`, 통합 시험에서 `sample_count` 거부 확인 | MOCK VERIFIED |
| 6 | 순서 뒤섞임 | `test_out_of_order_reordered_by_index`, 보드 `test_out_of_order_samples_are_slotted_by_index`, 통합 시험에 주입 | MOCK VERIFIED |
| 7 | 스캔 번호 중복 | `test_duplicate_and_stale_scan_id_rejected`, 통합 시험에서 `duplicate_scan_id` 거부와 CSV 번호 고유성 확인 | MOCK VERIFIED |
| 8 | 불완전 스캔 | `test_incomplete_scan_accepted_with_missing_slots`, 보드 `scan_done` 유실/시간 초과 시험, 통합 CSV에 `missing` 기록 | MOCK VERIFIED |
| 9 | SAFE 경계 | `Analysis.Thresholds` | MOCK VERIFIED |
| 10 | WARNING 경계 | `Analysis.Thresholds` | MOCK VERIFIED |
| 11 | DANGER 경계 | `Analysis.Thresholds`, 통합 시험에서 `DANGER` 관측 | MOCK VERIFIED |
| 12 | UNKNOWN 판정 | `Analysis.AllInvalidUnknown`, `Markers.NoValidSampleDeletesPointsAndNearest` | MOCK VERIFIED |
| 13 | 위험도 히스테리시스 | `Analysis.Hysteresis` | MOCK VERIFIED |
| 14 | 다가오는 장애물 | `Analysis.Approaching`, 통합 시험에서 네트워크 경로로 `APPROACHING` 관측 | MOCK VERIFIED |
| 15 | 정지한 장애물 | `Analysis.Stationary` | MOCK VERIFIED |
| 16 | 측정 잡음 | `Analysis.NoiseAndIsolatedSpikeRejected`, `Analysis.InvalidBreaksApproachRun` | MOCK VERIFIED |
| 17 | 각도 불일치 | `test_angle_mismatch_rejected`, `Analysis.GeometryChangeResets`, 통합 시험에서 `angle_mismatch` 거부 확인 | MOCK VERIFIED |
| 18 | 통신 끊김 | `test_reconnect` (가상 보드 중단 → `DISCONNECTED`, 마커 전체 삭제, CSV `data_expired` 기록), `Analysis.DataGapResets` | MOCK VERIFIED |
| 19 | 자동 재연결 | `test_reconnect`: 4.7초에 끊김, 9.3초에 재연결, 이후 20 스캔 수신 | MOCK VERIFIED |
| 20 | 11번째 스캔에서 가장 오래된 기록 삭제 | `Analysis.HistoryKeepsTenScans`, `Markers.ScanMarkersContent` (기록 9 + 현재) | MOCK VERIFIED |
| 21 | CSV 출력 검증 | `test_csv_writer` (5개), 통합 `test_csv_files`, 실제 데이터(§5.3) | MOCK VERIFIED (+ 실제 데이터) |
| 22 | 마커 만료 | `Markers.ExpiredMarkersClearEverything`, 마커 수명 3초, `test_reconnect` 전체 삭제 | MOCK VERIFIED (화면 효과는 NOT TESTED) |
| 23 | ROS 2 발행/구독 통합 | `test_pipeline.test_end_to_end` (실제 노드, 실제 DDS, 가상 WebSocket) | MOCK VERIFIED |
| 24 | 가상 시각화 토픽 | `test_pipeline`: `/radar/markers` 에 zones, rays, current_points, history, nearest, status 포함 | MOCK VERIFIED |

---

## 4. C단계: 가상 통합 시험

```mermaid
flowchart LR
    A["가상 보드<br/>WebSocket"] --> B["radar_ws_receiver"] --> C["/scan"] --> D["obstacle_monitor"] --> E["마커·경고·CSV"]
```

위 전체 흐름을 `test_pipeline`, `test_reconnect` 에서 자동으로, `run_pc.sh --mock --no-rviz` 로 직접 실행해 확인했습니다 (demo 시나리오: SAFE → APPROACHING → WARNING → DANGER). **MOCK VERIFIED.**
가상 보드는 실제 보드 메시지와 **정확히 같은 항목**을 만듭니다 (`test_mock_messages_have_exactly_the_board_fields`, 실제 기록과 비교).

---

## 5. D단계: 실제 UNO Q 하드웨어

앱은 11:43:04 UTC에 `arduino-app-cli app start` 로 한 번 시작했고, 아래 측정 동안 **재시작하지 않았습니다** (세션 `20261201T114304Z-1`).

```mermaid
flowchart LR
    A["11:43<br/>앱 시작"] --> B["Run 1<br/>센서 무전원<br/>유효 0"] --> C["12:02<br/>센서 전원 연결"] --> D["Run 2<br/>유효 97~100 %"]
```

### 5.1 Run 1: HC-SR04 **전원 미연결** (11:43:04 – 약 12:02 UTC)

사용자가 나중에 이 시간 동안 센서에 외부 전원이 없었음을 확인했습니다.

| 항목 | 값 |
| --- | --- |
| 전송한 스캔 | 약 860개 (12:01:36 기준 849) |
| 유효 측정 | **0** |
| `no_echo` | 9,459회 (TRIG 후 6 ms 안에 ECHO가 한 번도 올라오지 않음) |
| `missing` | 7 (첫 스캔: 앱이 스캔 도중 시작됨, `complete=false` 로 정확히 표시) |
| Bridge / 펌웨어 | `radar_get_config` 정상, servo_ok = 1, 스캔당 11칸, -75…+75°/15° |

결과: **데이터 경로는 HARDWARE VERIFIED, 거리 측정은 센서 무전원으로 FAILED.**
이는 이전 프로젝트의 12월 1일 결과(110개 중 0개 유효)와 같은 현상이지만, 이전에는 원인을 구분할 수 없었고 이번에는 실패 이유 코드 덕분에 바로 구분할 수 있었습니다.

### 5.2 Run 2: HC-SR04 **전원 연결** (약 12:02 UTC부터, 같은 세션, 재시작 없음)

12:01:36 → 12:02:36 사이에 `no_echo` 증가가 멈추고 즉시 유효 거리가 나오기 시작했습니다.

| 기록 | 명령 | 스캔 | 유효 | 무효 | 훑는 시간(ms) 최소/중간/최대 | 주기(ms) 최소/중간/최대 |
| --- | --- | --- | --- | --- | --- | --- |
| A | `scripts/capture_live.sh --scans 10` (`docs/evidence/powered_capture_1.json`) | 연속 10개 (969–978), 모두 완전, 각 11칸 | **110/110 (100 %)** | 0 | 861 / 863 / 865 | 1312 / 1315 / 1325 |
| B | `--scans 45` (`powered_capture_2_long.json`) | 연속 45개 (991–1035), 모두 완전 | **489/495 (98.8 %)** | `echo_timeout` 6 | 856 / 861 / 872 | 1307 / 1311 / 1315 |
| 보드 통계 12:02:36 → 12:11:38 | `/health` | 412 | 약 4,405/4,532 (97.2 %) | `echo_timeout` 122, `too_far` 5 | – | – |

기록 A (단위 mm, 데이터상 정지 장면):

```text
scan  -75  -60  -45  -30  -15   +0  +15  +30  +45  +60  +75
 969 1058 1059 1042  775  751  759  764  765  768  507  508
 970 1075 1075 1047  808  775  750  746  751  760  834  717
 971 1055 1042  991  979  770  750  750  765  763  441  511
 972 1050 1066 1021  794  765  765  758  762  762  773  507
 973 1061  703 1036  779  766  766  750  762  767  724  498
 ... (10 스캔, 전체 표는 증거 파일 참고)
각도별 중앙값: -75:1060 -60:1045 -45:1028 -30:792 -15:766 0:754 +15:750 +30:762 +45:763 +60:764 +75:508 mm
```

> 973번 스캔의 -60°(703 mm)처럼 정지 상태에서도 **한 번씩 튀는 값**이 있습니다. 접근 판단에 "연속 2회" 조건을 둔 이유입니다.

기록 B 동안에는 장면이 **정지 상태가 아니었습니다.** 1018번 스캔에서 대부분 방향이 45–92 mm로 나오는데, 센서 바로 앞에 물체를 댄 것으로 보입니다. 따라서 기록 B는 센서가 실제 변화에 반응함을 보여 주지만, 정지 장면에서의 오탐 측정용으로는 쓸 수 없습니다.

| 요구 사항 | 상태 | 증거 |
| --- | --- | --- |
| HC-SR04가 실제 거리 측정 | **HARDWARE VERIFIED** (전원 연결 시) | 기록 A/B, echo_us × 0.1715 = distance_mm (예: 6170 µs → 1058 mm) |
| MCU ↔ Linux 데이터 교환 | **HARDWARE VERIFIED** | Bridge로 14,378개 수신, 중복·잘못된 칸·각도 불일치·늦은 값 0, MCU 재시작 0 |
| 스캔당 11칸 | **HARDWARE VERIFIED** | 모든 기록 스캔이 11칸, 각도 -75…+75 간격 15 |
| 측정 시간 간격 | **HARDWARE VERIFIED** | 0, 86, 171 … 858 ms (설정한 85 ms 간격), 훑는 시간 약 861 ms + 복귀 450 ms = 주기 약 1.31초 |
| 센서 시간 초과 처리 | **HARDWARE VERIFIED** | `no_echo` (무전원), `echo_timeout`, `too_far` 를 실제 하드웨어에서 관측, 칸별로 보고 |
| 서보가 150°를 15° 간격으로 회전 | **부분 검증 (간접)** | 서보 연결 정상(`servo_ok=1`), 명령 각도 확인, 각도마다 거리는 안정적이면서 각도 간에는 뚜렷이 다름(-75° 약 1.06 m, 0° 약 0.75 m, +75° 약 0.5 m) → 고정된 센서로는 나올 수 없는 결과. **실제 회전을 눈으로 확인: NOT TESTED** |
| Run 시 스캔 시작 | **`arduino-app-cli app start` 로 검증** (App Lab의 Run이 쓰는 방식). **App Lab 화면에서 Run 클릭: NOT TESTED** |
| 네트워크 주소에서 데이터 수신 | **HARDWARE + NETWORK VERIFIED (같은 기기)** | 보드 안 컨테이너에서 `192.168.0.194:8765` (보드 Wi-Fi IP)로 WebSocket과 `/health` 접속 |
| PC 없이도 스캔 지속 | **VERIFIED** | PC 접속/해제 5회 동안 계속 스캔 ("PC client ... disconnected (clients=0); scanning continues") |

### 5.3 실제 데이터 CSV

`docs/evidence/live_csv/`: 26 스캔, raw 286줄 (= 26 × 11), 유효 266, 무효 20 (모두 `echo_timeout`, 거리 빈 칸). raw와 summary의 스캔 번호 일치, 위험도 WARNING 20 / DANGER 6.

---

## 6. E단계: 외부 PC 네트워크

| 요구 사항 | 상태 |
| --- | --- |
| PC가 Wi-Fi로 UNO Q 주소에 접속 | **NOT TESTED**: 별도 PC가 없었음. 수신 노드는 `ws://192.168.0.194:8765/radar` (보드 Wi-Fi 주소)에 접속했지만, 보드 자신에서 접속했으므로 데이터가 실제 Wi-Fi 구간을 지나지 않음 |
| 수신 노드 접속, 실제 스캔 수신, `/scan` 에 실제 데이터 발행 | **보드 내부(같은 기기)에서 VERIFIED**: Jazzy 컨테이너에서 `run_pc.sh --host 192.168.0.194`. `ros2 topic info /scan -v`: 발행 radar_ws_receiver, 구독 obstacle_monitor, BEST_EFFORT. `ros2 topic hz /scan`: 0.755 Hz (주기 1.324–1.325초). `/radar/obstacle_alert` 실시간 수신 (scan_id 1147, WARNING, 0.605 m @ +75°) (`docs/evidence/live_ros_topics_20261201.txt`) |
| 연결 끊김 처리 | **MOCK VERIFIED** (`test_reconnect`). 실제 하드웨어에서는 PC 접속 해제 후 보드 쪽 정상 유지 확인. PC–보드 사이 Wi-Fi 단절: **NOT TESTED** |
| WSL2 NAT에서 나가는 연결 | **NOT TESTED** (설계상 나가는 TCP만 사용) |

---

## 7. F단계: RViz2

| 요구 사항 | 상태 |
| --- | --- |
| RViz2에서 실시간 스캔, 거리 갱신, 위험도 색, 기록 흐려짐, 움직이는 물체 접근 표시 | **NOT TESTED** (검증 컨테이너에 RViz2가 없고 화면도 없음). 마커 내용(색, 투명도, 전체 삭제, 이름)은 단위 시험으로 확인했지만 실제 화면과 `radar.rviz` 시점 방향은 미확인 |
| CSV에 실제 데이터 기록 | **보드 내부에서 VERIFIED** (§5.3) |
| 실제로 움직이는 물체로 접근 감지 | **NOT VERIFIED**: 실측 데이터에서 `APPROACHING` 이 나왔으나(예: +45°: 1.46 m → 1.09 m, 2 스캔) 장면이 바뀌는 중이었고, 움직임을 알고 있는 통제 실험은 하지 않음. 일부는 다중 경로 반사 때문일 수 있음 ([PROJECT_REPORT.md §16](PROJECT_REPORT.md#16-알려진-한계)) |

---

## 8. 요약

| 구분 | 완료 | 미완료 |
| --- | --- | --- |
| 빌드 | 펌웨어, App Lab 배포본, ROS 패키지 | x86_64 PC에서 빌드 |
| 자동 시험 | 보드 15/15, PC 45/45, 필수 24항목 | — |
| 실제 하드웨어 | 측정, Bridge, 11칸, 시간 간격, 실패 이유, PC 없이 지속 | 서보 회전 육안 확인, App Lab Run 클릭 |
| 네트워크 | 보드 자신의 Wi-Fi 주소로 WebSocket·ROS 2·CSV | 별도 PC의 Wi-Fi 수신, WSL2 |
| 화면 | 마커 내용 단위 시험 | RViz2 실제 표시, 통제된 접근 시험 |
