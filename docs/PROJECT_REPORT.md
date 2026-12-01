# radar-ros2 프로젝트 상세 보고서

UNO Q 초음파 레이더 → Wi-Fi WebSocket 전송 → 외부 PC의 ROS 2 Jazzy → 장애물 위험도·접근 경고·최근 10회 기록·CSV·RViz2.
모든 경로는 앱 폴더 `~/ArduinoApps/radar-ros2` 기준입니다. 검증 증거는 [TEST_REPORT.md](TEST_REPORT.md) 와 `docs/evidence/` 에 있습니다.
발표용 요약은 [PROJECT_REPORT02.md](PROJECT_REPORT02.md) 를 참고하세요.

---

## 1. 프로젝트 목적

Arduino App Lab에서 **Run** 버튼 하나로 실제 초음파 레이더가 회전·측정을 시작하고, 외부 PC가 Wi-Fi로 측정값을 받아 ROS 2/RViz2에서 **실시간 거리, 장애물 위험도, 접근 경고, 최근 10회 스캔**을 보여 주는 시스템을 만드는 것이 목표입니다. 원본 데이터와 분석 결과는 CSV로 저장합니다.

### 이전 프로젝트와 달라진 점

이전 프로젝트(`radar-app`, `ros2-urs-radar-app`)는 **보드 위 Docker 안에서 ROS 2 노드를 실행**하고, Wi-Fi 위의 **DDS**로 `/scan` 을 PC에 보냈습니다. 이번 작업에서는 전송 방식을 다음과 같이 바꿨습니다.

```mermaid
flowchart LR
  subgraph OLD["이전 방식"]
    direction LR
    O1["MCU"] --> O2["보드 Docker<br/>ROS 2 노드"] -->|"DDS over Wi-Fi<br/>멀티캐스트·방화벽 설정"| O3["PC ROS 2"]
  end
  subgraph NEW["이번 방식"]
    direction LR
    N1["MCU"] --> N2["보드 Python 앱<br/>App Lab 기본 환경"] -->|"WebSocket<br/>PC가 접속만"| N3["PC ROS 2<br/>DDS는 PC 내부만"]
  end
```

| 바꾼 점 | 이유 |
| --- | --- |
| 보드에서 Docker·ROS 2 제거, App Lab 기본 실행 환경만 사용 | 보드 쪽 설치·빌드가 단순해지고 Run 버튼만으로 시작 가능 |
| PC에 Docker, WSL 미러 네트워크 불필요 | WSL2 기본 NAT 상태에서도 "나가는 연결"은 항상 되기 때문 |
| DDS는 PC 내부(localhost)에서만 사용 | Wi-Fi에서 DDS 검색(멀티캐스트)이 막히거나 방화벽에 걸리는 문제를 원천 차단 |

---

## 2. 하드웨어 구조

```mermaid
flowchart LR
  subgraph Board["Arduino UNO Q"]
    direction TB
    STM["STM32U585 MCU<br/>Zephyr"]
    MPU["QRB2210 Linux<br/>Debian"]
    STM <-->|"내부 UART<br/>Router Bridge"| MPU
  end
  STM -->|"D7 TRIG 3.3 V"| HC["HC-SR04<br/>초음파 센서"]
  HC -->|"ECHO 5 V → 분배 → D8"| STM
  STM -->|"D9 PWM 50 Hz"| SG["SG90 서보<br/>센서를 싣고 회전"]
  PSU["5 V 전원"] --> SG
  PSU --> HC
  MPU -->|"Wi-Fi"| AP["공유기"] --> PC["Windows 11 PC<br/>WSL2"]
```

- 핀(이전 펌웨어와 동일): `sketch/radar_config.h` 의 `kTrigPin=7`, `kEchoPin=8`, `kServoPin=9`
- 유효 측정 범위: 20–2000 mm (`kMinRangeMm`, `kMaxRangeMm`), 이전과 동일

**UNO Q를 선택한 이유:** 한 보드 안에 **실시간 제어용 MCU(STM32)** 와 **Linux가 도는 MPU(Qualcomm)** 가 같이 있어, 센서 제어(정밀 타이밍)와 네트워크 처리(Wi-Fi, WebSocket)를 각각 잘하는 쪽에 맡길 수 있습니다.

---

## 3. 소프트웨어 구조

| 계층 | 파일 | 언어 |
| --- | --- | --- |
| MCU 펌웨어 | `sketch/sketch.ino`, `sketch/radar_config.h`, `sketch/radar_protocol.h`, `sketch/sketch.yaml` | C++ (Arduino/Zephyr) |
| 보드 Linux 앱 | `python/main.py`, `python/scan_assembler.py`, `python/stream_server.py`, `python/radar_protocol.py`, `app.yaml` | Python 3.13 |
| PC ROS 2 패키지 `radar_ros2_pc` | `pc/ros2_ws/src/radar_ros2_pc/` | C++17 (분석, 모니터, CSV, 마커), Python (네트워크 수신, 가상 보드) |
| 스크립트 | `scripts/setup_pc.sh`, `build_pc.sh`, `run_pc.sh`, `test_pc.sh`, `test_board.sh`, `capture_live.sh`, `verify_pc_on_board.sh` | bash |

### 3.1 소스코드 연결 지도

```mermaid
flowchart TB
    subgraph ROW1[" "]
        direction LR
        subgraph A["① MCU 펌웨어"]
            direction TB
            A1["radar_config.h<br/>핀·각도·시간 설정"]
            A2["radar_protocol.h<br/>상태 코드·메시지 이름"]
            A3["sketch.ino<br/>scan_step · read_echo"]
            A1 --> A3
            A2 --> A3
        end
        subgraph B["② 보드 Linux 앱"]
            direction TB
            B1["main.py<br/>Bridge 핸들러 등록"]
            B2["scan_assembler.py<br/>11칸 스캔 조립"]
            B3["stream_server.py<br/>WebSocket 서버"]
            B1 --> B2 --> B3
        end
    end
    subgraph ROW2[" "]
        direction LR
        subgraph C["③ PC 수신 · Python"]
            direction TB
            C1["ws_receiver.py<br/>접속·재연결"]
            C2["scan_schema.py<br/>메시지 검증"]
            C1 --> C2
        end
        subgraph D["④ PC 분석 · C++"]
            direction TB
            D1["obstacle_analysis.cpp<br/>위험도·접근"]
            D2["obstacle_monitor_node.cpp<br/>ROS 2 노드"]
            D3["marker_builder.cpp<br/>RViz2 마커"]
            D4["csv_writer.cpp<br/>CSV 비동기 저장"]
            D1 --> D2
            D2 --> D3
            D2 --> D4
        end
    end
    A3 -->|"Bridge.notify"| B1
    B3 -->|"WebSocket JSON"| C1
    C2 -->|"/scan"| D2
    style ROW1 fill:none,stroke:none
    style ROW2 fill:none,stroke:none
```

### 3.2 한 번의 스캔이 처리되는 순서

```mermaid
sequenceDiagram
  participant M as MCU 펌웨어
  participant L as Linux 앱 main.py
  participant W as StreamServer :8765
  participant R as PC 수신 노드
  participant O as PC 분석 노드
  L->>M: Bridge.call radar_get_config (성공할 때까지 재시도)
  loop 각도마다 약 86 ms
    M-->>L: notify radar_sample (1칸)
  end
  M-->>L: notify radar_scan_done (11칸 완료)
  L->>W: 스캔 JSON (11칸)
  W-->>R: WebSocket 메시지
  R->>R: 스키마 v1 검증
  R->>O: /radar/scan_info 후 /scan (같은 시각)
  O->>O: 위험도 + 접근 + 기록
  O-->>O: 마커, 경고, CSV (비동기)
```

**언어를 나눠 쓴 이유**

- **MCU = C++:** Arduino/Zephyr 환경의 기본 언어이며 마이크로초 단위 타이밍 측정이 가능합니다.
- **보드 Linux = Python:** App Lab 기본 실행 환경이 Python이고 `websockets` 라이브러리가 이미 들어 있어 추가 설치 없이 동작합니다.
- **PC 수신 = Python:** WebSocket 클라이언트를 C++로 만들면 외부 라이브러리가 더 필요합니다. Ubuntu 기본 패키지 `python3-websockets` 로 간단히 해결했습니다.
- **PC 분석 = C++:** 분석 로직은 ROS와 분리된 순수 C++ 클래스로 만들어 **ROS 없이도 단위 시험**이 가능하고, 실행 속도도 빠릅니다.

---

## 4. Arduino App Lab 연동

- `app.yaml` 에 앱 이름, 아이콘, 설명, `ports: [8765]` 를 선언했습니다. 추가 Brick은 없습니다(기본 실행 환경만 필요).
  `arduino-app-cli app ports` 결과는 `8765 app.yaml`, Docker는 `0.0.0.0:8765->8765/tcp` 로 포트를 엽니다.
- **Run** 을 누르면 펌웨어가 MCU에 기록되고 Python 컨테이너가 시작됩니다. MCU의 `setup()` 은 즉시 스캔을 시작합니다.
  `main.py` 는 Bridge 핸들러를 등록하고, WebSocket 서버를 켜고, `radar_get_config` 로 펌웨어를 확인합니다 (`python/main.py:fetch_firmware_config`, 130행). 실패하면 2초마다 재시도하며 조치 방법을 로그에 남깁니다.
- 로그(`arduino-app-cli app logs`)에는 **바로 행동으로 옮길 수 있는 정보**만 남깁니다.
  - 시작 단계별 성공 여부
  - 처음 3개 스캔의 칸별 거리 또는 실패 이유
  - 30초마다 통계 1줄
  - MCU 무응답 5초 이상
  - 서보 이상, MCU 재시작
  - 포트 충돌
  - PC 접속/해제 ("scanning continues" = 스캔은 계속됨)
- 스케치 라이브러리 버전은 `sketch/sketch.yaml` 에 고정했습니다: zephyr 1.0.0, Arduino_RouterBridge 0.4.4, Arduino_HardwareServo 0.0.1 등.
  → 라이브러리가 자동 업데이트되어 갑자기 동작이 바뀌는 일을 막기 위해서입니다.

---

## 5. MCU 스캔 알고리즘

```mermaid
flowchart LR
    A["복귀 대기<br/>-75°에서 450 ms"]
    B["서보 이동 후<br/>65 ms 안정화"]
    C{"이전 발사 후<br/>85 ms 지남?"}
    D["read_echo<br/>거리 측정"]
    E["radar_sample<br/>전송"]
    F{"11칸 완료?"}
    G["다음 각도<br/>+15°"]
    H["-75°로 복귀<br/>radar_scan_done"]

    A --> B --> C -->|"예"| D --> E --> F
    F -->|"아니요"| G --> B
    F -->|"예"| H --> A
```

`sketch/sketch.ino`:

- `scan_step()` (135행)은 `loop()` (196행)에서 `millis()` 로 시간을 확인하며 진행되는 **논블로킹 상태 기계**입니다.
  → `delay()` 로 멈춰 기다리지 않기 때문에 그 사이에도 1초 주기 heartbeat를 보낼 수 있습니다.
- **복귀 단계:** -75°로 명령한 뒤 `kReturnMs = 450` ms 기다립니다. (150°를 한 번에 돌아오므로 시간이 더 필요)
- **측정 단계:** 11개 각도마다 이동 후 `kSettleMs = 65` ms, 직전 발사 후 최소 `kPingIntervalMs = 85` ms를 기다린 뒤 `read_echo()` (51행)로 측정하고, 결과를 보내고, 15° 이동합니다. 마지막 칸 뒤에는 -75°로 돌아가며 `finish_scan()` (100행)을 호출합니다.
- `read_echo()` 동작:
  1. ECHO가 LOW인지 먼저 확인 (아니면 `echo_stuck_high`)
  2. TRIG에 12 µs 펄스 발사
  3. Zephyr 하드웨어 사이클 카운터(`k_cycle_get_32`)로 신호 시작·끝 시각을 잼 (이전 펌웨어에서 검증된 방식)
  4. 시간 제한을 두 개로 나눔: 신호 시작까지 6 ms (`no_echo`), 신호 길이 15 ms (`echo_timeout`)
  5. 거리 = `echo_us × 343 / 2000` mm (음속 343 m/s, 왕복이므로 ÷2), 이후 범위 검사로 `too_near` / `too_far` 판정
  - 가장 오래 기다리는 경우도 약 21 ms 로 제한됩니다.
- `SampleStatus` (`sketch/radar_protocol.h:23`)로 실패 이유를 구분합니다. 이 덕분에 **센서 전원 미연결 상황을 진단**할 수 있었습니다 (모든 칸 `no_echo`). 이전 펌웨어는 "무효" 하나만 있어서 불가능했습니다.
- `servo.attach()` 가 실패해도 1.4초마다 전부 `servo_fault` 인 스캔을 보냅니다. → Linux와 PC가 "서보 고장"을 화면에 표시할 수 있도록.
- 실측(센서 전원 연결): 칸별 측정 시각 0, 86, 171 … 858 ms, 한 번 훑는 시간 약 861 ms, 스캔 주기 약 1.31초.

### 설정값 선정 이유

| 항목 | 값 | 선정 이유 |
| --- | --- | --- |
| 스캔 범위 | -75° ~ +75° (150°) | 이전 프로젝트에서 120° → 150°로 넓혀 실측한 설정을 그대로 유지. 서보 한계(±90°)보다 15°씩 여유를 둠 (`static_assert` 로 ±90° 초과 금지) |
| 각도 간격 | 15° → 11칸 | HC-SR04 빔 폭이 약 ±15°라 더 촘촘히 재도 방향 구분 효과가 작고, 스캔 시간(약 1.3초)이 짧게 유지됨 |
| 발사 간격 | 85 ms | HC-SR04는 이전 초음파의 메아리가 사라지도록 60 ms 이상 간격이 필요 → 여유를 둬 85 ms (`static_assert` 로 60 ms 이하 금지) |
| 서보 안정화 | 65 ms | 15° 이동 후 흔들림이 멈추기 전 측정하면 방향이 틀어짐 |
| 복귀 대기 | 450 ms | +75° → -75° 로 150°를 크게 이동하므로 충분한 시간 필요 |
| 신호 길이 제한 | 15 ms | 2000 mm 왕복에 약 11.7 ms 필요 → 여유를 둔 값 |
| 편도 측정 | -75 → +75만 측정 | 복귀하면서도 재면 주기는 빨라지지만, 방향별 시간 간격이 일정하지 않아 접근 판단이 복잡해짐 |

---

## 6. Bridge 통신

메시지 형식은 [PROTOCOL.md §1](PROTOCOL.md#1-bridge-mcu--linux) 참고.

- **한 칸씩 `notify`:** 메시지가 항상 정수 7개로 작고 일정하며, 스캔 도중에도 Linux가 데이터를 받을 수 있습니다.
- **`ScanAssembler`** (`python/scan_assembler.py:14`)가 낱개 측정값을 다시 스캔으로 묶습니다.

```mermaid
flowchart LR
    A["radar_sample<br/>도착"] --> B{"새 스캔 번호?"}
    B -->|"예, 이전 미완료"| C["이전 스캔을<br/>불완전으로 내보냄"]
    B -->|"아니요"| D{"칸 번호 정상<br/>중복 아님?"}
    C --> D
    D -->|"예"| E["해당 칸에 저장"]
    D -->|"아니요"| F["통계만 증가<br/>버림"]
    E --> G{"scan_done 도착<br/>또는 3초 경과?"}
    G -->|"예"| H["11칸 스캔 생성<br/>빈 칸 = missing"]
```

  - 칸 번호(index) 기준으로 넣기 때문에 순서가 뒤바뀌어 도착해도 문제없고, 중복은 버립니다.
  - `radar_scan_done` 이 유실되면 다음 스캔 번호가 올 때, 또는 3초 시간 초과(`check_timeout`, 93행) 시 **불완전 스캔**으로 내보냅니다.
  - MCU 재시작(번호 감소)을 감지하고, Linux `scan_id` 는 계속 증가시킵니다.
  - 내보내는 스캔은 항상 11칸이며, 빠진 칸은 `failure_reason="missing"` 입니다.
- Bridge 핸들러는 Bridge 스레드에서 실행되며, 라이브러리 규칙에 따라 그 안에서 `Bridge.call` 을 호출하지 않습니다. 설정 확인 호출은 별도 스레드에서 실행합니다. (같은 스레드에서 호출하면 서로 기다리다 멈출 수 있음)
- 실제 하드웨어 결과: 14,378개 측정값, 중복 0, 잘못된 칸 번호 0, 각도 불일치 0, 늦게 온 값 0, MCU 재시작 0. 불완전 스캔은 1개(앱 시작 순간 스캔 도중이었던 첫 스캔).

---

## 7. Wi-Fi 데이터 전송

- `StreamServer` (`python/stream_server.py:25`)는 별도 스레드에서 asyncio `websockets` 서버를 실행합니다. → 네트워크가 느려도 Bridge 수신이 막히지 않습니다.
- PC마다 최대 16개 대기열(가득 차면 가장 오래된 것을 버림). 새로 접속한 PC는 `hello` 와 최신 스캔만 받고 밀린 과거 데이터는 받지 않습니다.
- 서버 ping 간격 5초, 1초 heartbeat 덕분에 PC는 `data_timeout_s` = 3초 안에 연결 끊김을 알아챕니다.
- `GET /health` 로 `curl` 에서 JSON 진단 정보를 볼 수 있습니다.

### 왜 DDS가 아니라 WebSocket인가

| 비교 | Wi-Fi 위 DDS (이전) | WebSocket (이번) |
| --- | --- | --- |
| 연결 방향 | 양쪽이 서로를 찾아야 함 (멀티캐스트 검색) | PC → 보드 한 방향 접속 |
| WSL2 | 미러 네트워크 모드 필요 | 기본 NAT 그대로 동작 |
| Windows 방화벽 | 들어오는 연결 허용 규칙 필요 | 설정 불필요 (나가는 연결) |
| 추가 설치 | 보드에 Docker + ROS 2 | App Lab에 `websockets` 기본 포함, Ubuntu는 `python3-websockets` |
| 데이터량 | — | 1.3초마다 약 1.5 kB JSON 1개 (충분히 작음) |
| 디버깅 | 전용 도구 필요 | `curl`, 브라우저로 바로 확인 |

---

## 8. ROS 2 노드 구조

```mermaid
flowchart LR
  WS(("ws://board:8765/radar"))
  MOCK["mock_radar_server<br/>가상 보드<br/>mode:=mock"]
  RX["radar_ws_receiver<br/>ws_receiver.py"]
  MON["obstacle_monitor<br/>obstacle_monitor_node.cpp"]
  RV["RViz2"]
  CSV[("CSV")]
  SUB["다른 구독자"]

  MOCK -.-> WS
  WS --> RX
  RX -->|"/scan<br/>Best Effort"| MON
  RX -->|"/radar/scan_info"| MON
  RX -->|"/radar/connection_status"| MON
  RX -->|"/scan"| RV
  MON -->|"/radar/markers"| RV
  MON -->|"경고·위험도·접근·최소거리"| SUB
  MON --> CSV
```

- **radar_ws_receiver** (Python, `radar_ros2_pc/ws_receiver.py:37` 의 `RadarReceiver`)
  - asyncio 클라이언트 스레드, 데이터 시간 초과 감지, 재연결 간격 1→5초로 점점 늘림 (보드가 꺼져 있을 때 과도한 재시도 방지)
  - 검증: `ScanValidator.validate` (`radar_ros2_pc/scan_schema.py:43`)
  - `/radar/scan_info` 를 먼저, 이어서 `/scan` 을 **같은 시각(stamp)** 으로 발행 (`_handle_scan`, 172행) → 분석 노드가 두 메시지를 시각으로 짝지을 수 있음
- **obstacle_monitor** (C++, `src/obstacle_monitor_node.cpp:103` 의 `class ObstacleMonitor`)
  - `on_scan` (171행): 분석 실행, 마커·경고 발행
  - `on_info` (213행): CSV용 부가 정보를 시각으로 연결. 1초 안에 짝이 없으면 추정 이유로 기록
  - `on_connection` (229행), `on_timer` (238행): 연결 끊김과 3.5초 데이터 없음을 `expire` (245행)로 처리
- 분석 핵심은 ROS와 독립적인 `ObstacleAnalyzer` (`include/radar_ros2_pc/obstacle_analysis.hpp:79`, `src/obstacle_analysis.cpp`) 입니다.
- 실행 파일 `launch/radar_pc.launch.py` (`mode:=live|mock`, `rviz`, `csv_output_dir` …), 파라미터는 `config/radar_pc.yaml`.

**가상 보드(mock)를 만든 이유:** 하드웨어가 없거나 센서가 고장 난 상황에서도 PC 쪽 전체 흐름을 시험하기 위해서입니다. 가상 보드는 실제 보드와 **똑같은 항목의 메시지**를 보내도록 실제 기록과 비교 시험했습니다.

---

## 9. RViz2 시각화

`rviz/radar.rviz`: 기준 좌표계 `radar_link`, 위에서 내려다보는 시점(TopDownOrtho), 0.25 m 격자, 좌표축, `/scan` (Best Effort, 흰 사각형), `/radar/markers`.
마커 생성: `src/marker_builder.cpp` (`build_scan_markers` 113행, `build_expired_markers` 219행, `risk_color` 104행).

| 이름(namespace) | 마커 종류 | 의미 |
| --- | --- | --- |
| `zones` | 호(LINE_STRIP), 경계선, 상자, 글자 | 0.5 m(빨강), 1.0 m(노랑), 2.0 m(회색) 호와 센서 몸체 |
| `rays` | LINE_LIST | 칸마다 광선 1개, 해당 칸 구역 색. 실패 방향은 옅은 회색으로 2 m까지 |
| `current_points` | SPHERE_LIST | 현재 스캔의 유효점, 거리별 초록/노랑/빨강 |
| `history` | SPHERE_LIST (id 1..15) | 이전 9개 스캔, 파란색, 오래될수록 투명. 안 쓰는 id는 삭제 명령을 보내 11번째 스캔에서 가장 오래된 것이 실제로 사라짐 |
| `nearest` | SPHERE | 최소 거리 점, **현재 위험도 색** (UNKNOWN이면 회색) |
| `approach` | ARROW (자홍색) | `APPROACHING` 방향 |
| `status` | 글자 | `DANGER 0.42 m @ +15 deg` / `APPROACHING +0 deg -0.24 m in 2 scans` / `valid 10/11 history 10 scan 123 link CONNECTED` |

데이터 마커는 3초 수명을 가져 분석 노드가 죽어도 화면에서 저절로 사라집니다. 시간 초과·연결 끊김 시에는 전체 삭제(DELETEALL) 후 고정 구역과 회색 `UNKNOWN NO DATA` 글자를 표시합니다.
→ **오래된 데이터가 화면에 남아 "지금도 안전하다"고 오해하는 상황을 막기 위해서**입니다.

---

## 10. 장애물 위험도 판단

```mermaid
flowchart LR
    A["/scan 11칸"] --> B["유효한 칸만 선택<br/>유한값·범위 안"]
    B --> C{"유효 칸 있음?"}
    C -->|"아니요"| U["UNKNOWN"]
    C -->|"예"| D["최소 거리 d"]
    D --> E{"d ≤ 0.50 m"}
    E -->|"예"| R["DANGER"]
    E -->|"아니요"| F{"d ≤ 1.00 m"}
    F -->|"예"| W["WARNING"]
    F -->|"아니요"| S["SAFE"]
```

- `classify_distance` (`src/obstacle_analysis.cpp:41`): d ≤ 0.50 m **DANGER**, d ≤ 1.00 m **WARNING**, 그 외 **SAFE**. d는 스캔에서 **유효한** 거리 중 최솟값입니다. 유효 기준은 유한값이면서 [range_min, range_max] 안에 있는 것 (`is_valid_range`, 37행). 유효 칸이 하나도 없으면 **UNKNOWN** 이며, 무효값이 0 m가 되는 일은 없습니다.
- **히스테리시스** (`apply_hysteresis`, 67행): 위험도가 **올라갈 때는 즉시**, **내려갈 때는 경계를 0.05 m 더 넘어야** 합니다. 예) DANGER는 0.55 m를 넘을 때까지 유지, WARNING은 1.05 m를 넘을 때까지 유지.
  → 물체가 0.50 m 근처에서 조금만 흔들려도 DANGER↔WARNING이 계속 깜빡이는 것을 막기 위해서입니다. 위험 쪽으로는 지연 없이 반응해 안전을 우선했습니다.
- 경계값, 히스테리시스, 시간 초과는 모두 ROS 파라미터이며, warning ≤ danger 처럼 잘못 설정하면 노드가 시작을 거부합니다.

**경계값 선정 이유:** 센서 측정 범위가 2 m이므로 그 절반(1 m)을 경고, 1/4(0.5 m)을 위험으로 잡아 시연 공간에서 단계 변화가 잘 보이도록 했습니다. 실제 용도에 맞춰 조정이 필요한 시연용 값입니다.

---

## 11. 접근 감지

`ObstacleAnalyzer::update` (`src/obstacle_analysis.cpp:81`), 방향(칸)별로 판단합니다.

```mermaid
flowchart LR
    A["현재 스캔<br/>i번째 방향"] --> B{"현재·이전 모두<br/>유효?"}
    B -->|"아니요"| Z["연속 횟수 0"]
    B -->|"예"| C{"감소량<br/>0.05 ~ 0.75 m?"}
    C -->|"아니요"| Z
    C -->|"예"| D["연속 횟수 +1"]
    D --> E{"연속 2회 이상?"}
    E -->|"예"| F["APPROACHING"]
    E -->|"아니요"| G["다음 스캔 대기"]
```

1. 현재 유효 거리를 이전 스캔의 **같은 방향** 값과 비교합니다.
2. **인정되는 감소**는 0.05 m ≤ (이전 − 현재) ≤ 0.75 m 입니다. 더 큰 변화는 새로운 반사면이나 튄 값으로 보고 연속 횟수를 초기화합니다.
3. 무효 측정, 0.05 m 미만 변화, 거리 증가도 연속 횟수를 초기화합니다.
4. 어느 방향이든 인정 감소가 **연속 2회 이상**(`approach_consecutive_scans`)이면 **APPROACHING**. 근거로 각도, 시작·최근 거리, 총 변화량, 횟수를 보고합니다.
5. 초기화 후 3개 스캔이 쌓이기 전이거나 비교 가능한 방향이 없으면 **UNKNOWN**, 그 외에는 **NOT_APPROACHING**.
6. 3.5초 넘는 데이터 공백, 시각 역행, 각도 구성 변경, 연결 끊김, 데이터 만료 시 분석을 초기화합니다.

**이렇게 만든 이유**

- **같은 방향끼리만 비교:** 다른 방향의 최소 거리끼리 비교하면 물체가 옆으로 움직인 것을 "다가온다"로 착각할 수 있습니다.
- **연속 2회 조건:** 초음파는 한 번씩 튀는 값이 흔합니다(실측: 정지 상태에서 1059 → 703 → 1036 mm). 한 번의 감소로는 판단하지 않습니다.
- **최대 0.75 m 제한:** 1.3초 만에 0.75 m 이상 줄어드는 것은 실제 이동보다 반사면이 바뀐 경우일 가능성이 큽니다.

> **주의:** 이것은 방향별 초음파 거리값의 **추세**입니다. 물체를 식별하거나 여러 방향에 걸쳐 추적하거나 속도를 추정하지 않습니다. 1 m 거리에서 15° 간격은 옆으로 약 26 cm이고, HC-SR04 빔은 약 ±15°라서 측정값은 그 원뿔 안 어디에서든 나올 수 있습니다.

---

## 12. 최근 10회 누적

`ObstacleAnalyzer::history()` 는 `HistoryScan` (유효점만) 을 담는 deque이며 `history_size` = 10 으로 제한됩니다.
현재 스캔 + 이전 9개를 그리고, 11번째 스캔이 들어오면 가장 오래된 것을 꺼냅니다 (시험 `Analysis.HistoryKeepsTenScans`).
분석이 초기화될 때마다 기록도 지워서 **연결이 끊기기 전의 오래된 점이 새 데이터와 섞이지 않게** 했습니다.

**10회로 정한 이유:** 1회 약 1.3초이므로 10회는 약 13초 분량입니다. 최근 움직임을 보기에 충분하면서 화면이 너무 복잡해지지 않는 양입니다.

---

## 13. CSV 기록

저장 담당: `AsyncCsvWriter` (`src/csv_writer.cpp`)

```mermaid
flowchart LR
    A["분석 노드<br/>write_row"] -->|"즉시 반환"| B["대기열<br/>최대 20,000줄"]
    B --> C["백그라운드 스레드<br/>묶어서 쓰기"]
    C --> D[("새 CSV 파일<br/>O_EXCL 생성")]
```

- 대기열(최대 20,000줄)을 백그라운드 스레드가 처리해 묶음마다 기록·저장합니다. `write_row` 는 디스크를 직접 건드리지 않습니다. → 디스크가 느려도 분석과 화면 표시가 멈추지 않습니다.
- `create_unique_csv` (44행)는 `O_EXCL`(이미 있으면 실패) 로 파일을 만듭니다. 이름이 겹치면 `_1`, `_2` … 를 붙이며, 기존 파일은 절대 덮어쓰지 않습니다. → 이전 실험 기록 손실 방지.
- 쉼표·따옴표 처리는 표준 CSV 규칙(RFC 4180)을 따릅니다. → 엑셀 등에서 바로 열 수 있음.

`radar_raw_<run>.csv`: 측정 지점 1개당 1줄 (헤더 `kRawHeader`, `src/obstacle_monitor_node.cpp:39`)

| 열 | 의미 |
| --- | --- |
| scan_id, session_id | 보드 스캔 식별 정보 (`/radar/scan_info` 에서) |
| timestamp, ros_stamp_ns | ISO-8601 UTC 시각과 `/scan` 시각(ns) (PC 수신 시각) |
| sample_index, angle_deg | 0..10, -75…+75 |
| distance_mm | 유효하면 정수 mm, 무효면 **빈 칸** |
| valid | 1/0 |
| failure_reason | `no_echo`, `echo_timeout`, `too_near`, `too_far`, `echo_stuck_high`, `servo_fault`, `missing`, … |
| echo_us | MCU의 원본 에코 시간 |
| minimum_distance_m, risk_level, approach_status, connection_status | 스캔 단위 분석 결과 (줄마다 반복) |

`radar_summary_<run>.csv`: 스캔 1회당 1줄 + `data_expired` 이벤트 줄 (헤더 `kSummaryHeader`, 43행)
scan_id, timestamp, ros_stamp_ns, session_id, mcu_scan_id, complete, sample_count, valid_count,
minimum_distance_m (없으면 빈 칸), minimum_angle_deg, risk_level, raw_risk_level, approach_status,
approach_angle_deg, approach_change_m, approach_consecutive_scans, history_scans, connection_status, event.

**파일을 2개로 나눈 이유:** 원본(raw)은 각도별 분석·센서 특성 확인용, 요약(summary)은 시간에 따른 위험도·접근 변화를 한눈에 보는 용도입니다.

---

## 14. 측정 성능

### 14.1 이전 프로젝트 기준값 (이번에 재현한 것이 아님, `~/ros2-urs-rebase.QpSO2t/PROJECT02.md` 인용)

| 날짜 | 이전 시스템 | 결과 |
| --- | --- | --- |
| 2026-11-29 | 기존 레이더 펌웨어 + 보드 ROS 노드 | 110개 중 108개 유효 |
| 2026-12-01 | 동일 | 110개 중 0개 유효, 10 스캔, 주기 1.397–1.400초, 원인 특정 불가 |

### 14.2 이번 구현으로 측정한 값

| 항목 | 값 | 출처 |
| --- | --- | --- |
| 펌웨어 크기 | 플래시 98,664 B, RAM 39,924 B | arduino-cli / 앱 빌드 |
| 스캔당 칸 수 | 11 (-75…+75°, 15°) | 모든 실측 기록 |
| 칸 간격 | 86 ms (발사 간격 85 ms) | `offset_ms` |
| 훑는 시간 / 주기 | 856–872 ms / 1307–1325 ms | 기록 A + B |
| PC 쪽 `/scan` 주기 | 0.755 Hz (1.324–1.325초) | `ros2 topic hz /scan` |
| 센서 전원 미연결 | 유효 0, `no_echo` 9,459회 (센서 무전원, 사용자 확인) | 보드 통계 |
| 센서 전원 연결 | 110/110 (A), 489/495 (B), 412 스캔 기준 약 97.2 % | 기록 / 통계 |
| 각도별 반복성 (정지, 기록 A) | 0°: 749–766 mm, +15°: 746–764 mm, -75°: 1013–1076 mm | 기록 A |
| PC 재연결 시간 | 4.6초 (가상 보드: 4초 중단 + 재시도 간격) | `test_reconnect` |

> **주의:** 유효율(97–100 %)은 **측정 성공률**이지 **거리 정확도**가 아닙니다. 줄자로 잰 실제 거리와의 비교는 아직 하지 않았습니다.

---

## 15. 시험 결과

요약 (상세 명령과 증거는 [TEST_REPORT.md](TEST_REPORT.md)):

- 보드 시험 15/15, PC 시험 6개 묶음 45/45 통과, 필수 가상 시험 24개 항목 모두 포함
- 펌웨어, App Lab 배포본, ROS 패키지 빌드 성공
- 실제 하드웨어 데이터 경로 검증 (센서 무전원 → 전원 연결 순서)
- 실제 데이터가 ROS `/scan`, 경고, CSV까지 도달 (보드 자체 네트워크에서)

**시험하지 못한 것:**
- 별도 PC에서 Wi-Fi로 수신
- WSL2 환경
- RViz2 화면 표시
- 서보 회전을 눈으로 확인
- 움직이는 물체로 통제된 접근 시험
- App Lab 화면에서 Run 버튼 직접 클릭

---

## 16. 알려진 한계

- **초음파 자체의 한계:**
  - 빔이 넓고(약 30°), 매끈한 면에서 빗나가는 반사와 여러 경로 반사(다중 경로)가 생김
  - 기록 A에서 정지 상태임에도 한 번씩 튀는 값 발생 (예: -60°: 1059 → 703 → 1036 mm)
  - 부드럽거나 비스듬한 표면은 `echo_timeout` 발생
- 보고하는 각도는 **서보에 명령한 각도**이지 실제로 잰 방향이 아닙니다.
- **접근 감지:**
  - 연속 2회 감소가 필요해 판단까지 약 2.6초(1.31초 주기 기준) 걸립니다. 한 스캔에 0.75 m 넘게 다가오는 매우 빠른 접근은 의도적으로 무시합니다.
  - 다중 경로 반사가 우연히 두 번 연속 감소하면 `APPROACHING` 이 잘못 나올 수 있습니다. 실측에서 나온 접근 판정(예: +45°: 1.46 → 1.09 m)은 주변이 바뀌는 중에 발생해 정확성이 확인되지 않았습니다.
- **시각:** `/scan` 시각은 PC 수신 시각입니다. 보드와 PC 간 시계 동기화는 없으며, MCU 기준 시간은 `sweep_ms`, `period_ms`, `offset_ms` 에 남겨 둡니다.
- **보안:** WebSocket은 인증·암호화가 없습니다 (같은 네트워크 내부 사용 전제).
- **첫 스캔:** 앱이 스캔 도중 시작되면 첫 스캔은 대부분 불완전하며, 그렇게 표시됩니다.
- **검증 환경:** PC 패키지는 x86_64 WSL2 PC가 아니라 arm64 컨테이너에서 검증했습니다.

---

## 17. 향후 개선

- 움직이는 물체로 통제 실험을 해 `approach_min_decrease_m`, `approach_consecutive_scans` 값을 조정하고, 다중 경로 대응용 방향별 중앙값 필터 추가
- 왕복 측정(450 ms 복귀 대기 제거)으로 스캔 속도 약 40 % 향상. 단, 접근 비교에 방향별 시간 차 계산이 필요
- WebSocket에 선택적 토큰 인증과 TLS 암호화 추가 (`websockets` 가 둘 다 지원)
- 시간 동기화(heartbeat에 NTP 오프셋 포함)로 `/scan` 을 측정 시각 기준으로 표시
- 다른 ROS 도구용 정적 TF와 방향별 `sensor_msgs/Range` 발행
- `docs/evidence/*.json` 실측 기록을 가상 보드로 재생해 실제 데이터 기반 회귀 시험
