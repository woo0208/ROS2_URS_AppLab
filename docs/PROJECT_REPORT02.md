# PROJECT02 발표 보고서 — UNO Q 초음파 레이더의 Wi-Fi 스트리밍과 ROS 2 장애물 분석

> 상세 근거: [PROJECT_REPORT.md](PROJECT_REPORT.md) (설계·알고리즘) · [TEST_REPORT.md](TEST_REPORT.md) (시험 증거) · [PROTOCOL.md](PROTOCOL.md) (메시지 형식) · [README](../README.md) (설치·실행)

---

## 1. 프로젝트 개요

### 1.1 개발 목표

Arduino UNO Q에 **초음파 센서(HC-SR04)** 와 **서보모터(SG90)** 를 연결해 **주변 물체의 방향과 거리를 측정**하고,
외부 PC의 ROS 2에서 **위험도 판단·접근 경고·최근 10회 기록·CSV 저장·RViz2 시각화**까지 수행하는 레이더 시스템입니다.

목표는 세 가지입니다.

1. App Lab에서 **Run 버튼 하나**로 측정 시작
2. PC에서 **명령어 한 줄**로 수신·분석·저장·화면 표시 시작
3. 측정 실패를 **0 m로 속이지 않고 원인까지** 보여 주기

### 1.2 전체 시스템 구성

```mermaid
flowchart LR
    A["STM32 MCU<br/>서보·초음파 제어"]
    B["Linux Python 앱<br/>스캔 조립"]
    C["WebSocket<br/>Wi-Fi :8765"]
    D["PC 수신 노드<br/>/scan 발행"]
    E["PC 분석 노드<br/>위험도·접근"]
    F["RViz2"]
    G["CSV 저장"]

    A -->|"Bridge"| B --> C --> D --> E --> F
    E --> G
```

**구성 이유**

- **Arduino UNO Q:** 센서 제어용 MCU와 Linux가 도는 MPU가 한 보드에 있어, 정밀 타이밍이 필요한 측정과 네트워크 처리를 나눠 맡길 수 있습니다.
- **Arduino Bridge:** 두 프로세서 간 통신을 직접 만들지 않고 보드 기본 기능을 활용했습니다.
- **WebSocket:** PC가 보드로 "접속만" 하면 되므로, 이전에 가장 어려웠던 Wi-Fi 위 DDS 설정(방화벽, WSL2 미러 모드, 멀티캐스트)이 모두 필요 없어졌습니다.
- **ROS 2 + RViz2:** 표준 메시지(`LaserScan`)로 발행하면 별도 시각화 프로그램 없이 RViz2를 그대로 쓸 수 있습니다.

### 1.3 이전 버전(기말과제)과 무엇이 달라졌나

| 구분 | 이전 (기말과제) | 이번 (PROJECT02) | 바꾼 이유 |
| --- | --- | --- | --- |
| 보드 소프트웨어 | Docker 안의 ROS 2 C++ 노드 | App Lab 기본 Python 앱 | 설치·빌드 단순화, Run 하나로 시작 |
| 보드 → PC 전송 | Wi-Fi 위 DDS | WebSocket(JSON) | 네트워크 설정 문제 제거, `curl` 로 바로 확인 가능 |
| 측정 요청 방식 | Linux가 MCU에 요청 (Linux가 멈추면 스캔도 멈춤) | MCU가 **스스로 계속 스캔** | PC·Linux 상태와 무관하게 센서 동작 |
| 실패 표시 | "무효" 하나 | 실패 이유 7종 | 0/110 무효 때 원인을 알 수 없었던 문제 해결 |
| PC 기능 | `/scan` 표시 | 위험도·접근·10회 기록·CSV 2종·자동 재연결 | 단순 표시 → 판단·기록까지 |

---

## 2. 주요 구현 기능 및 소스코드

### 2.1 MCU — 서보 회전과 초음파 측정

MCU가 전원을 켜자마자 스스로 -75°부터 +75°까지 15°씩 이동하며 거리를 재고, 한 칸 잴 때마다 바로 Linux로 보냅니다.

```mermaid
flowchart LR
    A["-75°에서<br/>450 ms 대기"]
    B["이동 후<br/>65 ms 안정화"]
    C["초음파 발사<br/>85 ms 간격"]
    D["거리 계산<br/>실패 이유 판정"]
    E["1칸 전송<br/>radar_sample"]
    F{"11칸<br/>완료?"}
    G["+15° 이동"]
    H["복귀<br/>scan_done"]

    A --> B --> C --> D --> E --> F
    F -->|"아니요"| G --> B
    F -->|"예"| H --> A
```

| 항목 | 설정 | 선정 이유 |
| --- | --- | --- |
| 스캔 범위 | 150° (-75°~+75°) | 기말과제에서 120° → 150°로 넓혀 실측한 설정 유지 |
| 각도 간격 | 15° → 11칸 | HC-SR04 빔 폭이 약 ±15°라 더 촘촘해도 방향 구분 효과가 작고, 주기가 약 1.3초로 짧게 유지됨 |
| 발사 간격 | 85 ms | 이전 초음파 메아리 간섭 방지 (센서 권장 60 ms 이상, 코드에서 강제) |
| 측정 방향 | 편도 (-75 → +75) | 방향별 측정 시간 간격이 일정해야 접근 판단이 단순해짐 |
| 대기 방식 | 논블로킹(`millis()`) | `delay()` 로 멈추지 않아 측정 중에도 1초 생존 신호 전송 가능 |

**측정 실패를 0 m로 보내지 않는 이유:** "0 m"는 "바로 앞에 물체가 있다"로 오해될 수 있습니다. 대신 실패 이유를 구분해 보냅니다.

| 실패 이유 | 의미 | 의심할 원인 |
| --- | --- | --- |
| `no_echo` | 반사 신호가 시작조차 안 됨 | 센서 전원·배선 |
| `echo_timeout` | 반사 신호가 너무 김 | 2 m 안에 물체 없음 (빈 공간이면 정상) |
| `too_near` / `too_far` | 20 mm 미만 / 2000 mm 초과 | 측정 범위 밖 |
| `echo_stuck_high` | 신호선이 계속 HIGH | 센서 이상·단락 |
| `servo_fault` | 서보 연결 실패 | 서보 배선·전원 |
| `missing` | 칸이 도착하지 않음 (Linux가 추가) | 통신 유실, 앱 시작 직후 |

### 2.2 보드 Linux — 스캔 조립과 WebSocket 전송

```mermaid
flowchart LR
    A["Bridge 수신<br/>1칸씩"] --> B["ScanAssembler<br/>칸 번호로 정리"]
    B --> C{"scan_done 또는<br/>3초 경과?"}
    C -->|"예"| D["11칸 스캔 JSON<br/>빈 칸 = missing"]
    D --> E["StreamServer<br/>PC별 대기열 16개"]
    E --> F["WebSocket 전송<br/>+ 1초 heartbeat"]
```

| 처리 | 선정 이유 |
| --- | --- |
| 칸 번호 기준 정리 | 순서가 뒤바뀌거나 중복으로 와도 올바른 스캔 생성 |
| 3초 시간 초과 | 완료 신호가 유실돼도 스캔이 영원히 멈추지 않음 |
| Linux 전용 스캔 번호 | MCU 리셋으로 번호가 1로 돌아가도 PC가 중복으로 착각하지 않음 |
| PC별 대기열 16개 | 느린 PC 때문에 메모리가 계속 늘지 않고, 늦게 접속해도 최신 데이터 수신 |
| 1초 heartbeat | 스캔 주기(1.3초)보다 촘촘하게 보내 PC가 3초 안에 끊김 감지 |
| `/health` 주소 | `curl` 만으로 보드 상태 확인 가능 |

### 2.3 외부 PC — 수신, 위험도, 접근, 기록, 시각화

```mermaid
flowchart LR
    A["WebSocket<br/>수신"] --> B["스키마 검증<br/>11칸·각도·번호"]
    B --> C["/scan<br/>LaserScan"]
    C --> D["위험도<br/>히스테리시스"]
    C --> E["접근 감지<br/>같은 방향 연속 2회"]
    D --> F["RViz2 마커<br/>10회 기록"]
    E --> F
    D --> G["CSV<br/>raw·summary"]
    E --> G
```

**위험도 판단** — 유효한 거리 중 최솟값 기준

| 상태 | 조건 | 해제 조건 (히스테리시스) |
| --- | --- | --- |
| DANGER | 0.50 m 이하 | 0.55 m 초과 시 해제 |
| WARNING | 1.00 m 이하 | 1.05 m 초과 시 해제 |
| SAFE | 1.00 m 초과 | — |
| UNKNOWN | 유효 거리 없음 | — |

- **히스테리시스를 넣은 이유:** 경계(0.50 m) 근처에서 값이 조금만 흔들려도 상태가 계속 깜빡이는 것을 막습니다. **위험 쪽으로는 즉시 반응**하고, 안전 쪽으로 내려갈 때만 여유를 둬 안전을 우선했습니다.

**접근 감지** — **같은 방향**에서 0.05~0.75 m 감소가 **연속 2회** 이상이면 `APPROACHING`

- **같은 방향끼리만 비교:** 물체가 옆으로 움직인 것을 "다가온다"로 착각하지 않도록
- **연속 2회:** 정지 상태에서도 1059 → 703 → 1036 mm 처럼 한 번 튀는 값이 실제로 관측됨
- **최대 0.75 m:** 1.3초 만에 그 이상 줄면 이동보다 반사면 변화일 가능성이 큼

**RViz2 표시와 CSV**

- 최근 10회 스캔을 파란 점으로 겹쳐 그리고 오래될수록 옅게 → "계속 있는 물체"와 "튄 값"을 눈으로 구분
- 데이터가 3.5초 끊기면 화면을 비우고 `UNKNOWN NO DATA` 표시 → 오래된 화면을 보고 "안전하다"고 오해하는 것 방지
- CSV는 별도 스레드에서 기록하고 매번 새 파일 생성 → 분석이 느려지지 않고 이전 실험 기록을 덮어쓰지 않음

### 2.4 주요 소스코드

```mermaid
flowchart TB
    subgraph ROW1[" "]
        direction LR
        subgraph A["① MCU 펌웨어 · C++"]
            direction TB
            A1["radar_config.h<br/>핀·각도·시간"]
            A2["radar_protocol.h<br/>상태 코드"]
            A3["sketch.ino<br/>scan_step · read_echo"]
            A1 --> A3
            A2 --> A3
        end
        subgraph B["② 보드 Linux · Python"]
            direction TB
            B1["main.py<br/>Bridge 핸들러"]
            B2["scan_assembler.py<br/>11칸 조립"]
            B3["stream_server.py<br/>WebSocket"]
            B1 --> B2 --> B3
        end
    end
    subgraph ROW2[" "]
        direction LR
        subgraph C["③ PC 수신 · Python"]
            direction TB
            C1["ws_receiver.py<br/>접속·재연결"]
            C2["scan_schema.py<br/>검증"]
            C1 --> C2
        end
        subgraph D["④ PC 분석 · C++"]
            direction TB
            D1["obstacle_analysis.cpp<br/>위험도·접근"]
            D2["obstacle_monitor_node.cpp<br/>ROS 2 노드"]
            D3["marker_builder.cpp<br/>RViz2 마커"]
            D4["csv_writer.cpp<br/>CSV"]
            D1 --> D2 --> D3
            D2 --> D4
        end
    end
    A3 -->|"Bridge.notify"| B1
    B3 -->|"WebSocket"| C1
    C2 -->|"/scan"| D2
    style ROW1 fill:none,stroke:none
    style ROW2 fill:none,stroke:none
```

| 구분 | 파일 · 함수 | 구현 기능 |
| --- | --- | --- |
| ① MCU | [radar_config.h](../sketch/radar_config.h) | 핀, 스캔 범위, 대기 시간 (잘못된 값은 컴파일 단계에서 차단) |
| ① MCU | [sketch.ino](../sketch/sketch.ino) · `scan_step()` | 논블로킹 스캔 상태 기계 |
| ① MCU | [sketch.ino](../sketch/sketch.ino) · `read_echo()` | 초음파 시간 측정, 거리 계산, 실패 이유 판정 |
| ② Linux | [main.py](../python/main.py) · `fetch_firmware_config()` | 시작 시 펌웨어 설정 확인 (실패 시 2초마다 재시도) |
| ② Linux | [scan_assembler.py](../python/scan_assembler.py) · `ScanAssembler` | 낱개 측정값 → 11칸 스캔, 유실·중복·MCU 리셋 처리 |
| ② Linux | [stream_server.py](../python/stream_server.py) · `StreamServer` | WebSocket 서버, PC별 대기열, `/health` |
| ③ PC | [ws_receiver.py](../pc/ros2_ws/src/radar_ros2_pc/radar_ros2_pc/ws_receiver.py) · `RadarReceiver` | 접속, 1→5초 재연결, `/scan` 발행 |
| ③ PC | [scan_schema.py](../pc/ros2_ws/src/radar_ros2_pc/radar_ros2_pc/scan_schema.py) · `ScanValidator` | 메시지 검증, ROS 표준 무효값(`inf`/`NaN`) 변환 |
| ④ PC | [obstacle_analysis.cpp](../pc/ros2_ws/src/radar_ros2_pc/src/obstacle_analysis.cpp) · `ObstacleAnalyzer::update()` | 위험도, 히스테리시스, 접근 감지, 10회 기록 (ROS 없이 시험 가능) |
| ④ PC | [obstacle_monitor_node.cpp](../pc/ros2_ws/src/radar_ros2_pc/src/obstacle_monitor_node.cpp) | 토픽 구독·발행, 데이터 끊김 처리 |
| ④ PC | [marker_builder.cpp](../pc/ros2_ws/src/radar_ros2_pc/src/marker_builder.cpp) | RViz2 마커 (구역, 점, 기록, 화살표, 글자) |
| ④ PC | [csv_writer.cpp](../pc/ros2_ws/src/radar_ros2_pc/src/csv_writer.cpp) | 비동기 CSV, 덮어쓰기 방지 |
| 실행 | [run_pc.sh](../scripts/run_pc.sh) | PC 전체를 명령 한 줄로 실행 (`--mock` 으로 하드웨어 없이도 가능) |

---

## 3. 구현 결과 및 검증

### 3.1 진행 현황

```mermaid
flowchart LR
    A["1. 정적 검사<br/>완료"] --> B["2. 빌드<br/>완료"] --> C["3. 자동 시험<br/>60/60 완료"] --> D["4. 실제 보드<br/>완료"] --> E["5. 보드 내 ROS 2<br/>완료"] --> F["6. 외부 PC Wi-Fi<br/>남음"] --> G["7. RViz2 화면<br/>남음"]
    style A fill:#d4edda
    style B fill:#d4edda
    style C fill:#d4edda
    style D fill:#d4edda
    style E fill:#d4edda
    style F fill:#f8d7da
    style G fill:#f8d7da
```

| 단계 | 내용 | 결과 |
| --- | --- | --- |
| 1 | 문법·설정 파일 검사 | 통과 |
| 2 | 펌웨어(플래시 98,664 B), App Lab 배포본, ROS 패키지 빌드 | 통과 |
| 3 | 자동 시험: 보드 15개 + PC 45개, 필수 가상 시험 24항목 | **60/60 통과** |
| 4 | 실제 UNO Q: 센서 측정, Bridge, 11칸, 실패 이유, PC 없이 지속 | 통과 |
| 5 | 보드 안에서 PC 프로그램 실행: 실제 데이터 → `/scan` → 경고 → CSV | 통과 |
| 6 | 별도 PC가 실제 Wi-Fi로 수신 (WSL2 포함) | **미시험** |
| 7 | RViz2 화면 확인, 움직이는 물체 접근 시험 | **미시험** |

### 3.2 실제 측정 결과

| 측정 항목 | 결과 |
| --- | ---: |
| 센서 무전원 상태 | 유효 0, `no_echo` 9,459회 → **원인 즉시 식별** |
| 기록 A (연속 10 스캔, 정지 장면) | **110/110 유효 (100 %)** |
| 기록 B (연속 45 스캔) | 489/495 유효 (98.8 %) |
| 약 9분 누적 (412 스캔) | 약 97.2 % 유효 |
| 칸 간격 / 한 번 훑는 시간 | 86 ms / 약 861 ms |
| **1 스캔 주기** | **약 1.31초** (PC `/scan` 0.755 Hz) |
| Bridge 수신 14,378개 중 중복·각도 오류 | **0** |
| 각도별 반복성 (정면 0°) | 749–766 mm |
| PC 재연결 (가상 보드) | 4.6초 |

> **98~100 %는 측정 성공률이지 거리 정확도가 아닙니다.** 줄자로 잰 실제 거리와 비교하는 검증은 별도로 필요합니다.

각도마다 거리가 일정하면서 각도끼리는 뚜렷이 달랐습니다 (-75° 약 1.06 m, 0° 약 0.75 m, +75° 약 0.5 m). 센서가 고정돼 있으면 나올 수 없는 결과이므로 **서보가 실제로 회전하고 있음을 간접 확인**했습니다.

---

## 4. 개발 중 발생한 문제와 해결

| # | 발생 문제 | 원인 | 해결 방법 |
| --- | --- | --- | --- |
| 1 | 이전 시스템에서 110개 측정이 전부 무효, 원인 불명 | 펌웨어가 모든 실패를 "무효" 하나로 기록 | 실패 이유 7종으로 세분화 |
| 2 | 새 시스템에서도 9,459회 연속 `no_echo` | **센서에 전원이 연결되지 않음** | 실패 코드로 원인 특정 → 전원 연결 후 즉시 100 % |
| 3 | Wi-Fi 위 DDS 설정이 복잡하고 불안정 | 멀티캐스트 검색, 방화벽, WSL2 미러 모드 필요 | WebSocket으로 전송 방식 변경, DDS는 PC 내부만 |
| 4 | 외부 PC를 사용할 수 없음 | 작업 환경에서 Windows/WSL2 접근 불가 | 보드 안에 같은 Ubuntu 24.04 + Jazzy 컨테이너를 만들어 PC 스크립트 그대로 검증 |
| 5 | 히스테리시스 시험 실패 | float `0.55f` = 0.5500000119 로 경계를 넘음 | 시험 값을 0.545 m로 수정 (분석 코드 정상) |
| 6 | 통합 시험에서 접근 상황 미관측 | ROS 시작(약 2.5초) 전에 가상 접근 구간이 끝남 | 시나리오를 14 스캔마다 반복 |
| 7 | 종료 시 오류 메시지 | ROS 종료 후 WebSocket 스레드가 발행 시도 | 발행 전 상태 확인 |
| 8 | `run_pc.sh` 실행 오류 | 빈 `mock_faults:=` 인자 거부, 터미널의 이전 DDS 설정 상속 | 값이 있을 때만 인자 전달, 실행 시 항상 `LOCALHOST` 재설정 |

### 문제 1·2. "왜 측정이 안 되는지 모르는" 문제

이전 시스템은 2026-12-01 시험에서 110개가 모두 무효였는데, 펌웨어가 실패를 하나의 값으로만 기록해 **센서 문제인지, 배선인지, 빈 공간인지** 알 수 없었습니다.

새 펌웨어는 신호가 시작되지 않은 경우(`no_echo`)와 너무 긴 경우(`echo_timeout`) 등을 나눠 기록합니다. 그 결과 새 시스템 첫 실행에서 9,459회 모두 `no_echo` 만 나오는 것을 보고 "**센서가 아예 반응하지 않는다 → 전원 문제**"라고 바로 판단할 수 있었고, 전원 연결 직후 110/110 유효를 확인했습니다.

### 문제 3·4. 네트워크와 검증 환경

ROS 2의 DDS는 장치끼리 서로를 자동으로 찾는 방식이라 Wi-Fi·WSL2·방화벽 설정이 모두 맞아야 했습니다. 보드 → PC 구간을 **PC가 접속만 하면 되는 WebSocket**으로 바꿔 이 문제를 구조적으로 없앴습니다.

또한 작업 중 Windows PC에 접근할 수 없어, 보드 안에 **PC와 같은 운영체제·ROS 버전의 컨테이너**를 만들고 PC용 스크립트를 그대로 실행해 검증했습니다. 다만 CPU 구조(arm64)가 실제 PC(x86_64)와 다르고 데이터가 실제 Wi-Fi를 지나지 않았다는 한계가 있습니다.

---

## 5. 한계 및 향후 계획

### 5.1 현재 한계

| 항목 | 한계 | 개선 계획 |
| --- | --- | --- |
| 외부 PC | 실제 Wi-Fi·WSL2 수신 미검증 | 같은 Wi-Fi의 PC에서 `run_pc.sh --host` 실행 |
| RViz2 | 실제 화면 미확인 (마커 내용만 단위 시험) | WSLg로 화면 확인 |
| 거리 정확도 | 실제 거리와 비교하지 않음 | 0.45 / 0.75 / 1.10 m 기준 측정 |
| 서보 각도 | 명령 각도와 실제 각도 차이 미측정, 회전 육안 미확인 | 각도 보정, 영상 기록 |
| 접근 감지 | 움직임을 아는 통제 실험 없음, 다중 경로 반사로 오탐 가능, 판단까지 약 2.6초 | 이동 실험으로 값 조정, 방향별 중앙값 필터 |
| 시각 | `/scan` 시각은 PC 수신 시각 (시계 동기화 없음) | heartbeat에 시간 오프셋 포함 |
| 보안 | WebSocket 인증·암호화 없음 (내부망 전제) | 토큰 인증, TLS |
| App Lab | 화면에서 Run 클릭은 미확인 (같은 동작의 CLI로 검증) | 발표 시연에서 확인 |

HC-SR04는 빔이 약 30°로 넓어 물체의 정확한 방향을 구분하기 어렵고, 각도별로 순서대로 재기 때문에 움직이는 물체는 실제와 다르게 표시될 수 있습니다. 접근 감지는 **방향별 거리 추세**이지 물체 추적이나 속도 측정이 아닙니다.

### 5.2 남은 작업

1. 별도 PC(Windows 11 + WSL2)에서 실제 Wi-Fi로 수신 및 RViz2 화면 확인
2. 기준 거리에서 SAFE / WARNING / DANGER 전환 확인 및 거리 오차 측정
3. 평판을 스캔마다 약 0.15 m씩 이동시키는 통제된 접근 시험
4. 서보 회전 육안 확인 및 각도 보정
5. 왕복 측정으로 스캔 속도 약 40 % 향상 검토
6. 실측 기록(`docs/evidence/*.json`)을 가상 보드로 재생하는 회귀 시험

### 5.3 결론

Arduino UNO Q를 이용해 **초음파 측정 → Bridge → Wi-Fi WebSocket → ROS 2 `/scan` → 위험도·접근 판단 → RViz2 마커·CSV** 까지 이어지는 전체 흐름을 구현했습니다.

- Wi-Fi 위 DDS를 WebSocket으로 바꿔 **PC 쪽 네트워크 설정을 없앴고**, Run 버튼과 명령 한 줄로 실행됩니다.
- 실패 이유를 세분화해 이전에는 알 수 없었던 **센서 전원 문제를 바로 찾아냈고**, 전원 연결 후 **110/110(100 %)**, 장시간 **약 97 %** 유효 측정과 **약 1.31초 스캔 주기**를 확인했습니다.
- 자동 시험 **60/60** 통과, 실제 데이터가 보드 안의 ROS 2 `/scan`, 경고, CSV까지 도달함을 확인했습니다.

남은 핵심은 **별도 PC의 실제 Wi-Fi 수신과 RViz2 화면 확인**, 그리고 **거리 정확도·접근 감지의 통제 실험**입니다.
