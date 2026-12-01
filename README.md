<img width="1919" height="1030" alt="image" src="https://github.com/user-attachments/assets/c8982449-8444-48a4-bca3-f877906895f1" />


# Radar ROS 2 Stream — UNO Q 초음파 레이더 → ROS 2 Jazzy / RViz2

Arduino UNO Q 보드에 **초음파 거리 센서(HC-SR04)** 를 **서보모터(SG90)** 위에 올려, 좌우로 돌려 가며 주변 물체까지의 거리를 재는 **간이 레이더**입니다.

- 센서는 **-75° ~ +75°** 범위를 **15° 간격**으로 돌며 한 바퀴(스캔)에 **11개 지점**을 측정합니다.
- Arduino App Lab에서 **Run** 버튼만 누르면 측정이 시작되고, 측정값은 Wi-Fi를 통해 **WebSocket(포트 8765)** 으로 외부 PC에 전달됩니다.
- 외부 PC(Windows 11 + WSL2 Ubuntu 24.04 + ROS 2 Jazzy)는 이 데이터를 받아 ROS 2 표준 메시지(`/scan`)로 바꾸고, **위험도·접근 여부를 판단**하고, **CSV로 저장**하고, **RViz2 화면에 표시**합니다. 이 모든 과정이 **명령어 한 줄**로 시작됩니다.

| 문서 | 내용 |
| --- | --- |
| [docs/PROJECT_REPORT02.md](docs/PROJECT_REPORT02.md) | **발표용 종합 보고서** (진행 상황·남은 일·한계·문제 해결 정리) |
| [docs/PROJECT_REPORT.md](docs/PROJECT_REPORT.md) | 상세 설계, 알고리즘, 선정 이유, 측정 결과 |
| [docs/TEST_REPORT.md](docs/TEST_REPORT.md) | 실제로 실행한 시험과 실행하지 못한 시험의 증거 |
| [docs/PROTOCOL.md](docs/PROTOCOL.md) | 보드 내부 통신 및 네트워크 메시지 형식 |

> 이전 앱 `radar-app`, `ros2-urs-radar-app` 은 백업으로 그대로 남겨 두었습니다.
> 이 앱(`~/ArduinoApps/radar-ros2`)은 다른 앱에 의존하지 않고 단독으로 동작합니다.

---

## 1. 한눈에 보는 전체 흐름

```mermaid
flowchart LR
    A["① 센서·서보<br/>HC-SR04 + SG90"]
    B["② MCU<br/>STM32 펌웨어<br/>스캔 수행"]
    C["③ 보드 Linux<br/>Python 앱<br/>스캔 조립"]
    D["④ Wi-Fi<br/>WebSocket :8765<br/>JSON 전송"]
    E["⑤ PC 수신 노드<br/>/scan 발행"]
    F["⑥ PC 분석 노드<br/>위험도·접근 판단"]
    G["⑦ RViz2<br/>화면 표시"]
    H["CSV 저장"]

    A --> B -->|"Bridge"| C --> D --> E --> F --> G
    F --> H
```

| 단계 | 하는 일 | 왜 이렇게 나눴는가 |
| --- | --- | --- |
| ② MCU | 서보를 돌리고 초음파로 거리를 잰다 | 정확한 타이밍(마이크로초 단위)이 필요한 센서 제어는 실시간 처리가 가능한 MCU가 담당 |
| ③ 보드 Linux | 낱개로 들어오는 측정값 11개를 하나의 스캔으로 묶는다 | 네트워크·파일 처리는 Linux가 훨씬 쉽고, MCU는 측정에만 집중 가능 |
| ④ WebSocket | 스캔을 JSON 문자로 PC에 보낸다 | PC가 보드로 "접속만" 하면 되므로 방화벽·WSL2 네트워크 설정이 필요 없음 |
| ⑤~⑦ PC | ROS 2 표준 메시지로 바꾸고 분석·표시·저장 | 계산과 화면 표시는 성능 좋은 PC에서, ROS 2 표준 도구(RViz2) 그대로 활용 |

---

## 2. 하드웨어 연결

| 장치 | UNO Q 연결 |
| --- | --- |
| HC-SR04 TRIG (발사 신호) | **D7** |
| HC-SR04 ECHO (반사 신호) | ECHO → 2.2 kΩ → **D8**, D8 → 3.3 kΩ → GND (5 V 신호를 약 3.0 V로 낮춤) |
| HC-SR04 VCC / GND | 5 V, GND (**센서에 전원이 꼭 들어가야 함**: 전원이 없으면 모든 측정이 `no_echo`로 표시됨) |
| SG90 신호선 | **D9** (하드웨어 PWM, 1000–2000 µs) |
| SG90 전원 | 안정적인 5 V 전원, GND는 UNO Q·HC-SR04와 공통 |

**선정 이유**

- **핀 번호:** 이전 `radar-app` 펌웨어와 같은 배선을 그대로 사용해, 하드웨어를 다시 조립하지 않아도 되도록 했습니다.
- **전압 분배 저항:** HC-SR04의 ECHO 출력은 5 V인데, UNO Q의 MCU 입력은 3.3 V 기준이라 그대로 연결하면 보드가 손상될 수 있습니다. 저항 2개로 전압을 약 3.0 V로 낮췄습니다. (저항 값은 이전 프로젝트 문서 기준이며, 이번 작업 중 실제 배선을 눈으로 확인하지는 않았습니다.)
- **서보 전원 분리:** 서보는 움직일 때 순간적으로 전류를 많이 써서 보드 전원이 흔들릴 수 있으므로 별도 5 V 전원을 권장합니다.

핀·각도·시간 설정은 `sketch/radar_config.h` 한 곳에 모여 있습니다.
각도 기준은 **0° = 정면(ROS의 +X 방향)**, 위에서 내려다봤을 때 **양(+)의 각도 = 반시계 방향(+Y)** 입니다. 서보가 반대로 돈다면 `kReverseServo = true` 로 바꾸면 됩니다.

---

## 3. 소프트웨어 구조

```mermaid
flowchart LR
  subgraph UNOQ["Arduino UNO Q 보드"]
    direction LR
    MCU["STM32 펌웨어<br/>sketch/sketch.ino<br/>서보 회전 + 거리 측정"]
    PY["Linux Python 앱<br/>python/main.py<br/>ScanAssembler"]
    WS["WebSocket 서버 :8765<br/>python/stream_server.py<br/>JSON + /health"]
    MCU -->|"Bridge.notify<br/>측정값·스캔 완료·생존 신호"| PY --> WS
  end
  subgraph PC["외부 PC · WSL2 Ubuntu 24.04 · ROS 2 Jazzy"]
    direction LR
    RX["radar_ws_receiver<br/>Python<br/>수신·검증"]
    MON["obstacle_monitor<br/>C++<br/>위험도·접근·10회 기록"]
    RV["RViz2"]
    CSV["CSV 파일"]
    RX -->|"/scan<br/>/radar/scan_info"| MON
    MON -->|"/radar/markers"| RV
    MON --> CSV
  end
  WS -->|"Wi-Fi<br/>PC가 보드로 접속"| RX
```

**핵심 설계 원칙과 이유**

- **MCU는 혼자서도 계속 스캔합니다.** 전원이 켜지면(`setup()`) 바로 측정을 시작하고 Linux나 PC를 기다리지 않습니다. → PC 연결이 끊겨도 센서는 멈추지 않으며, 다시 연결되면 곧바로 최신 데이터를 받을 수 있습니다. Linux 쪽은 "전달"만 합니다.
- **한 번의 스캔은 언제나 11칸입니다.** 측정이 실패한 칸은 실패 이유(`no_echo`, `echo_timeout`, `too_near`, `too_far`, `echo_stuck_high`, `servo_fault`, `missing`)를 함께 보내며, **절대 0 m로 바꾸지 않습니다.** → "0 m"는 "바로 앞에 물체가 있다"로 오해될 수 있어 위험하기 때문입니다.
- **ROS 2 통신(DDS)은 Wi-Fi를 타지 않습니다.** 스크립트가 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 로 설정해 ROS 2 통신을 PC 내부로 한정합니다. → 이전 프로젝트에서 Wi-Fi 위 DDS 설정이 가장 까다로웠기 때문입니다.
- **PC에 Docker나 WSL 미러 네트워크 설정이 필요 없습니다.** PC는 보드로 TCP 연결을 "걸기만" 합니다.

> 용어 설명
> - **MCU**: 센서·모터를 직접 제어하는 작은 컴퓨터 칩 (UNO Q 안의 STM32)
> - **Bridge**: UNO Q 안에서 MCU와 Linux가 데이터를 주고받는 내부 통신 기능
> - **WebSocket**: 웹에서 쓰는 실시간 양방향 통신 방식. 한 번 연결하면 계속 데이터를 보낼 수 있음
> - **ROS 2 토픽**: ROS 2 프로그램끼리 데이터를 주고받는 "채널" (예: `/scan`)
> - **DDS**: ROS 2가 내부적으로 쓰는 통신 방식
> - **RViz2**: ROS 2 데이터를 3D 화면으로 보여 주는 표준 시각화 도구

---

## 4. 설치

### 4.1 UNO Q (Arduino App Lab)

보드의 `~/ArduinoApps/radar-ros2` 에 앱이 있습니다. App Lab에서 **Radar ROS 2 Stream** 을 열고 **Run** 을 누릅니다.
보드 터미널에서 같은 동작을 하려면:

```bash
arduino-app-cli app start ~/ArduinoApps/radar-ros2
arduino-app-cli app logs  ~/ArduinoApps/radar-ros2 --follow
```

로그 처음 몇 줄로 각 단계가 정상인지 확인할 수 있습니다.

```text
Bridge handlers registered: radar_sample, radar_scan_done, radar_heartbeat          ← 내부 통신 준비 완료
WebSocket stream listening on ws://0.0.0.0:8765/radar (health: http://<board-ip>:8765/health)   ← 네트워크 서버 시작
Firmware OK: protocol v1, 11 samples from -75 deg step 15 deg, range 20-2000 mm, pins TRIG=D7 ECHO=D8 SERVO=D9, servo_ok=True  ← 펌웨어 설정 확인
Scan 2 (mcu 5): 11/11 valid, complete=True, distances_mm=[...]                      ← 실제 측정값 수신
```

같은 Wi-Fi의 아무 컴퓨터에서 `curl http://<board-ip>:8765/health` 로 상태를 바로 확인할 수 있습니다.

### 4.2 외부 PC (Windows 11 → WSL2 Ubuntu 24.04 → ROS 2 Jazzy)

이 앱 폴더(또는 `pc/`, `scripts/` 만)를 WSL 안(예: `~/radar-ros2`)에 복사한 뒤:

```bash
cd ~/radar-ros2
bash scripts/setup_pc.sh      # 부족한 패키지 설치 (Jazzy가 없을 때만 ROS 2 저장소 추가)
bash scripts/build_pc.sh      # pc/ros2_ws 빌드 (패키지 radar_ros2_pc)
bash scripts/test_pc.sh       # 선택: 전체 자동 시험 (하드웨어 없이 실행 가능)
```

`setup_pc.sh --check` 는 설치 없이 부족한 항목만 보여 줍니다. 필수 패키지는 `ros-jazzy-ros-base ros-jazzy-rviz2 python3-websockets python3-colcon-common-extensions` 와 시험 도구입니다.

---

## 5. 실행 방법 (명령 한 줄)

```mermaid
flowchart LR
    A["UNO Q<br/>App Lab Run"] --> B["서보 회전 시작<br/>스트림 시작"]
    B --> C["PC<br/>run_pc.sh --host IP"]
    C --> D["수신 노드<br/>분석 노드<br/>CSV·RViz2 자동 실행"]
```

1. UNO Q: App Lab에서 **Run** 클릭 (서보가 움직이고 데이터 전송 시작)
2. PC (WSL2 터미널):

```bash
bash scripts/run_pc.sh --host <UNO-Q-IP>      # 예: --host 192.168.0.194
```

수신 노드(`radar_ws_receiver`), 분석 노드(`obstacle_monitor`), CSV 기록, RViz2(WSLg)가 한 번에 실행됩니다. 종료는 Ctrl-C.

- **하드웨어 없이 실행:** `bash scripts/run_pc.sh --mock` (기본 시나리오 `demo`: 물체가 다가와 DANGER가 된 뒤 멀어짐)
- **기타 옵션:** `--no-rviz`, `--csv-dir DIR`, `--port N`, `--scenario NAME`, `--faults LIST`

**한 줄 실행으로 만든 이유:** ROS 2는 노드마다 터미널을 따로 열고 환경 설정을 맞춰야 해서 실수가 잦습니다. 스크립트가 환경 설정·연결 확인·노드 실행을 모두 대신하도록 했습니다.

---

## 6. 네트워크 설정

- 보드와 PC는 **PC가 `<board-ip>:8765` 로 TCP 접속할 수 있는 네트워크**에 있어야 합니다. (게스트 Wi-Fi처럼 기기 간 통신을 막는 네트워크는 안 됨)
  보드 IP는 보드에서 `hostname -I` 또는 App Lab 네트워크 설정에서 확인합니다.
- **WSL2 기본(NAT) 네트워크 그대로 동작**합니다. PC가 보드 쪽으로 "나가는" 연결만 하기 때문입니다. 미러 모드는 필요 없습니다.
- Windows 방화벽은 기본적으로 나가는 연결을 막지 않습니다. `run_pc.sh` 가 `cannot reach` 경고를 내면 WSL과 PowerShell 양쪽에서 `curl http://<board-ip>:8765/health` 로 확인합니다.
- 보드 IP를 매번 입력하기 싫다면 `pc/ros2_ws/src/radar_ros2_pc/config/radar_pc.yaml` 의 `board_host` 에 고정할 수 있습니다.

---

## 7. ROS 2 토픽

| 토픽 | 메시지 형식 | QoS | 발행 노드 | 내용 |
| --- | --- | --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Best Effort | radar_ws_receiver | 거리 11개, 좌표계 `radar_link`, 시작 각 -75°, 간격 15°. 무효값: `+inf`(범위 내 반사 없음), `-inf`(너무 가까움), `NaN`(측정 불가) |
| `/radar/scan_info` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | radar_ws_receiver | 스캔 번호, 세션, 완전성, 칸별 실패 이유, 원본 mm, 에코 시간 (`/scan` 과 같은 시각) |
| `/radar/connection_status` | `std_msgs/msg/String` | Reliable, transient local | radar_ws_receiver | `CONNECTING` / `CONNECTED` / `DISCONNECTED` |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 기본값 | radar_ws_receiver | 1초마다 수신기 상태와 통계 |
| `/radar/markers` | `visualization_msgs/msg/MarkerArray` | Reliable | obstacle_monitor | 구역, 광선, 현재 점, 최근 10회 기록, 최근접 점, 접근 화살표, 상태 글자 |
| `/radar/obstacle_alert` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | obstacle_monitor | 위험도, 최소 거리와 각도, 접근 상태, 거리 변화 |
| `/radar/risk_level` | `std_msgs/msg/String` | Reliable | obstacle_monitor | `SAFE` / `WARNING` / `DANGER` / `UNKNOWN` |
| `/radar/approach_status` | `std_msgs/msg/String` | Reliable | obstacle_monitor | `APPROACHING` / `NOT_APPROACHING` / `UNKNOWN` |
| `/radar/min_distance` | `std_msgs/msg/Float32` | Reliable | obstacle_monitor | 유효한 최소 거리(m), 없으면 `NaN` |

> **QoS(전달 품질 설정)** — **Best Effort**: 빠르지만 일부 유실 허용 (센서 데이터는 다음 스캔이 곧 오므로 적합). **Reliable**: 유실 없이 전달 (경고·상태처럼 놓치면 안 되는 정보). **transient local**: 나중에 접속한 프로그램도 마지막 값을 받을 수 있음.

**판단 기준 (기본값)**
- 위험도: 0.50 m 이하 **DANGER**, 1.00 m 이하 **WARNING**, 그 외 **SAFE**, 유효값이 없으면 **UNKNOWN**. 경계 근처에서 깜빡이지 않도록 0.05 m 여유(히스테리시스)를 둡니다.
- 접근: **같은 방향**에서 0.05 m 이상 줄어드는 현상이 **연속 2번** 이상 나타나면 `APPROACHING`.
- 모든 값은 `config/radar_pc.yaml` 에서 바꿀 수 있습니다.

---

## 8. RViz2 화면

`run_pc.sh` 는 `pc/ros2_ws/src/radar_ros2_pc/rviz/radar.rviz` 설정을 불러옵니다. 기준 좌표계 `radar_link`, 위에서 내려다보는 시점, 0.25 m 격자, `/scan` 은 흰 사각형, `/radar/markers` 는 다음과 같이 표시됩니다.

| 표시 | 의미 |
| --- | --- |
| 빨강/노랑/회색 호 | 0.5 m / 1.0 m / 2.0 m 경계선 |
| 점·광선 색 | 각 점이 속한 구역 색 (초록/노랑/빨강), 측정 실패 방향은 옅은 회색 |
| 큰 구 | 가장 가까운 장애물. **현재 위험도 색**으로 표시 |
| 파란 점 | 이전 스캔(최대 9개 + 현재 = 10개). 오래될수록 옅어짐 |
| 자홍색 화살표 | `APPROACHING` 으로 판단된 방향 |
| 글자 | 위험도, 거리, 각도, 접근 여부, 연결 상태 |
| `UNKNOWN NO DATA` | 3.5초 동안 데이터가 없거나 연결이 끊기면 모든 데이터 표시를 지우고 표시 |

**최근 10회를 겹쳐 보여 주는 이유:** 초음파는 한 번의 측정이 튀는 경우가 많습니다. 이전 스캔을 옅게 겹쳐 두면 "계속 거기 있는 물체"와 "한 번 튄 값"을 눈으로 쉽게 구분할 수 있습니다.

직접 실행: `ros2 run rviz2 rviz2 -d $(ros2 pkg prefix radar_ros2_pc)/share/radar_ros2_pc/rviz/radar.rviz`

---

## 9. CSV 기록

`obstacle_monitor` 가 `pc/data/` (또는 `--csv-dir` 로 지정한 폴더)에 파일 2개를 만듭니다.

| 파일 | 내용 |
| --- | --- |
| `radar_raw_<YYYYmmdd-HHMMSS>.csv` | 측정 지점 1개당 1줄 (원본 데이터) |
| `radar_summary_<...>.csv` | 스캔 1회당 1줄 + 데이터 끊김(`data_expired`) 기록 |

- 실행할 때마다 **새 파일**을 만듭니다. 이름이 겹치면 `_1`, `_2` 를 붙이며 **이전 기록을 절대 덮어쓰지 않습니다.**
- 파일 쓰기는 별도 스레드에서 처리해 분석·화면 표시가 느려지지 않습니다.
- 측정 실패 거리는 `0` 이 아니라 **빈 칸**으로 기록합니다.

열 정의는 [docs/PROJECT_REPORT.md §13](docs/PROJECT_REPORT.md#13-csv-기록) 에 있습니다.

---

## 10. 시험

| 위치 | 명령 | 내용 |
| --- | --- | --- |
| PC | `bash scripts/test_pc.sh` | 45개 시험: C++ gtest(분석, CSV, 마커), pytest(메시지 검증), 통합 시험 2개(가상 보드 → 수신 → /scan → 분석 → 마커/CSV, 연결 끊김/재연결) |
| UNO Q | `bash scripts/test_board.sh` | 스캔 조립기·WebSocket 서버 시험 15개 (App Lab 실행 환경) |
| UNO Q | `bash scripts/capture_live.sh --scans 10` | 실행 중인 앱에서 연속 N회 스캔을 기록하고 각도별 거리·유효 여부·시간 출력 |
| UNO Q | `bash scripts/verify_pc_on_board.sh test\|run ...` | 검증 전용: PC용 스크립트를 보드의 Jazzy arm64 컨테이너에서 실행 |

---

## 11. 문제 해결

| 증상 | 원인 / 조치 |
| --- | --- |
| 모든 측정이 `no_echo` | ECHO 신호가 아예 안 옴: HC-SR04 전원 없음, TRIG(D7)·ECHO(D8) 선 빠짐, 분배 저항 오류. 센서 VCC 핀에 5 V가 들어오는지 확인 |
| `echo_timeout` 이 많음 | 해당 방향 2 m 안에 반사되는 물체가 없음 (빈 공간이면 정상), 또는 부드럽거나 비스듬한 표면 |
| `echo_stuck_high` | 다음 측정 시점에도 ECHO가 HIGH로 남아 있음: 응답이 매우 긴 호환 센서, 또는 ECHO 선 단락 |
| 모든 칸 `servo_fault` / 로그 `SERVO FAULT` | D9에서 서보 연결 실패. 스케치와 서보 전원 확인 |
| 보드 로그 `No data from the MCU for more than 5 s` | 스케치가 안 돌거나 Bridge 이름 불일치. `arduino-app-cli monitor` 로 확인 후 앱 재시작 |
| PC `Cannot connect to ws://...` | 앱 미실행, IP 오류, 다른 네트워크, Wi-Fi 격리. `curl http://<ip>:8765/health` |
| PC `Rejected message (...)` | 메시지 검증 실패 이유가 표시됨 (`sample_count`, `angle_mismatch`, `duplicate_scan_id` …). 펌웨어와 PC 설정이 같아야 함 (11개) |
| RViz2에 아무것도 안 보임 | Fixed Frame은 `radar_link`, `/scan` 표시의 Reliability는 Best Effort여야 함. `ros2 topic hz /scan` 으로 수신 확인 |
| 다른 터미널에서 토픽이 안 보임 | 그 터미널에서도 같은 `ROS_DOMAIN_ID` 와 `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 설정 |
| 스케치 수정이 반영 안 됨 | `arduino-app-cli app clean-cache user:radar-ros2 --force` 후 재시작 |
