# radar-ros2 통신 규칙(프로토콜)

이 시스템에는 데이터가 지나가는 **통신 구간이 두 개** 있습니다.

```mermaid
flowchart LR
    A["MCU<br/>STM32 펌웨어"]
    B["보드 Linux<br/>Python 앱"]
    C["외부 PC<br/>ROS 2 수신 노드"]

    A -->|"① Bridge<br/>MessagePack RPC<br/>보드 내부 UART"| B
    B -->|"② WebSocket<br/>JSON 문자 메시지<br/>Wi-Fi"| C
```

| 구간 | 방식 | 선정 이유 |
| --- | --- | --- |
| ① MCU ↔ Linux | Arduino Router **Bridge** (MessagePack RPC, 보드 내부 UART) | UNO Q가 기본 제공하는 기능이라 직접 통신 코드를 만들 필요가 없고, 정수 자료형이 그대로 유지됨 |
| ② Linux → PC | **WebSocket** (JSON 문자, 스키마 `radar-ros2.scan` 버전 1) | 사람이 읽을 수 있는 형식이라 디버깅이 쉽고, PC는 "접속만" 하면 되므로 네트워크 설정이 단순함 |

> **용어:** **RPC** = 다른 장치의 함수를 호출하는 방식. **notify** = 답장을 기다리지 않는 일방 전달. **call** = 답장을 기다리는 요청. **스키마** = 메시지에 어떤 항목이 들어가야 하는지 정한 약속.

---

## 1. Bridge (MCU ↔ Linux)

`sketch/radar_protocol.h` 에 정의되어 있고, 같은 내용을 `python/radar_protocol.py` 에 그대로 옮겨 두었습니다. (양쪽 값이 다르면 통신이 깨지므로 같은 표를 기준으로 관리)

| 방향 | 방식 | 이름 | 전달 값 |
| --- | --- | --- | --- |
| MCU → Linux | notify | `radar_sample` | `mcu_scan_id, sample_index, angle_deg, distance_mm, status, echo_us, offset_ms` (정수 7개) |
| MCU → Linux | notify | `radar_scan_done` | `mcu_scan_id, sample_count, sweep_ms, period_ms` |
| MCU → Linux | notify | `radar_heartbeat` | `uptime_ms, scans_completed, servo_ok, last_status` (1초마다, "살아 있음" 신호) |
| Linux → MCU | call | `radar_get_config` | 정수 17개 반환: 프로토콜 버전, 시작 각, 간격, 개수, 최소/최대 거리, 대기 시간들, 타임아웃들, 서보 상태, 핀 번호, 가동 시간, 완료 스캔 수 |

```mermaid
sequenceDiagram
    participant M as MCU
    participant L as Linux 앱
    L->>M: radar_get_config (설정 확인, 성공할 때까지 재시도)
    M-->>L: 정수 17개
    loop 각도마다 약 86 ms
        M-->>L: radar_sample (1칸)
    end
    M-->>L: radar_scan_done (11칸 끝)
    M-->>L: radar_heartbeat (1초마다)
```

**설계 이유**

- **측정값을 한 칸씩 바로 보냄 (`notify`):** 메시지 하나가 약 45바이트 이하로 항상 작고 일정합니다. Bridge의 RPC 버퍼(256바이트)보다 훨씬 작아 넘칠 위험이 없고, 스캔이 끝나기 전에도 Linux가 데이터를 받을 수 있습니다.
- **답장을 기다리지 않음:** MCU가 Linux의 응답을 기다리면 측정 타이밍이 밀립니다. `notify` 는 받는 쪽이 없어도 MCU가 멈추지 않습니다.
- **시작할 때 설정을 한 번 물어봄 (`call`):** Linux가 펌웨어의 각도·개수 설정을 직접 확인하므로, 펌웨어와 PC 설정이 어긋나면 바로 로그로 알 수 있습니다.

**상태 코드:** `0` 정상(ok), `1` no_echo(반사 신호 시작 없음), `2` echo_timeout(반사 신호가 너무 김 = 멀리 있음/반사 없음), `3` too_near(20 mm 미만), `4` too_far(2000 mm 초과), `5` echo_stuck_high(ECHO가 계속 HIGH), `6` servo_fault(서보 이상).
Linux는 도착하지 않은 칸에 `7` missing 을 추가로 붙입니다.

> **실패 이유를 여러 개로 나눈 이유:** 이전 펌웨어는 실패를 "무효" 하나로만 표시해서, 2026-12-01 시험에서 110개가 전부 무효였을 때 원인을 알 수 없었습니다. 이번에는 이유를 나눠 둔 덕분에 "센서 전원이 안 들어갔다(`no_echo` 만 발생)"는 사실을 바로 찾을 수 있었습니다.

---

## 2. WebSocket (Linux → PC)

- 접속 주소: `ws://<board-ip>:8765/radar` (경로는 아무거나 허용)
- 상태 확인: `GET http://<board-ip>:8765/health` → JSON 상태 반환 (브라우저나 `curl` 로 확인 가능)
- 접속하면 서버는 `hello` → 가장 최근 스캔 1개 → 이후 실시간 메시지 순서로 보냅니다.
- 접속한 PC마다 최대 16개 메시지만 대기열에 쌓고, 느린 PC는 가장 오래된 메시지부터 버립니다. → **메모리가 무한히 늘어나지 않고**, 늦게 접속해도 밀린 과거 데이터가 아니라 **최신 데이터**를 받습니다.
- PC는 `{"type":"ping"}` 을 보낼 수 있습니다.

```mermaid
flowchart LR
    A["PC 접속"] --> B["hello<br/>설정 정보"] --> C["최근 스캔 1개"] --> D["실시간 scan<br/>약 1.3초마다"]
    D --> E["heartbeat<br/>1초마다"]
```

### hello (접속 인사 + 설정 정보)
```json
{"type":"hello","schema":"radar-ros2.scan","schema_version":1,"session_id":"20261201T114304Z-1",
 "server":"radar-ros2 (Arduino UNO Q)",
 "geometry":{"start_deg":-75,"step_deg":15,"count":11,"min_range_mm":20,"max_range_mm":2000},
 "firmware_config":{"protocol_version":1,"count":11,"trig_pin":7,"echo_pin":8,"servo_pin":9,"servo_ok":1,"...":"..."},
 "linux_time":1796125384.41}
```

### scan (스캔 1회분 데이터)
```json
{"type":"scan","schema":"radar-ros2.scan","schema_version":1,"session_id":"20261201T114304Z-1",
 "scan_id":969,"mcu_scan_id":972,"complete":true,"linux_time":1796126654.59,
 "sweep_ms":861,"period_ms":1325,
 "geometry":{"start_deg":-75,"step_deg":15,"count":11,"min_range_mm":20,"max_range_mm":2000},
 "sample_count":11,"valid_count":11,
 "samples":[{"sample_index":0,"angle_deg":-75,"distance_mm":1058,"valid":true,"failure_reason":"",
             "status_code":0,"echo_us":6170,"offset_ms":0}, "... 10개 더 ..."]}
```

| 항목 | 의미 |
| --- | --- |
| `session_id` | 앱을 다시 시작하면 바뀜. `scan_id` 와 함께 쓰면 스캔을 하나로 특정할 수 있음 |
| `scan_id` | Linux가 매기는 번호. 같은 세션 안에서는 MCU가 재시작돼도 **계속 증가** |
| `mcu_scan_id` | MCU의 원래 번호 (MCU 재시작 시 1부터 다시 시작) |
| `complete` | 스캔 완료 신호가 왔고 11칸이 모두 도착했을 때만 `true` |
| `sweep_ms` | 첫 측정부터 마지막 측정까지 MCU 시간 (불완전 스캔이면 null) |
| `period_ms` | 연속된 두 스캔의 첫 측정 사이 시간 (첫 스캔은 null) |
| `samples[i].distance_mm` | 유효하면 정수 mm, 아니면 `null` (**0이 아님**) |
| `samples[i].failure_reason` | 유효하면 `""`, 아니면 위의 실패 이유 이름 |
| `samples[i].echo_us` | ECHO 신호가 HIGH였던 원본 시간(µs) (없으면 null) |
| `samples[i].offset_ms` | 스캔 첫 측정 기준 해당 칸의 측정 시각 |

**번호를 두 개(`scan_id`, `mcu_scan_id`) 둔 이유:** MCU가 리셋되면 번호가 1로 돌아가 PC 입장에서는 "이미 받은 스캔"으로 착각할 수 있습니다. Linux가 별도로 계속 증가하는 번호를 붙여 이런 혼동을 막았습니다.

### heartbeat (1초마다 상태 보고)
```json
{"type":"heartbeat","schema_version":1,"session_id":"...","linux_time":...,"clients":1,
 "mcu_alive":true,"mcu_last_seen_s":0.04,"servo_ok":true,"firmware_config_ok":true,
 "scans_sent":946,"last_scan_id":946,"last_valid_count":11,"failure_counts":{"echo_timeout":20},
 "assembler":{"samples":10335,"duplicate_samples":0,"...":0}}
```

스캔이 약 1.3초마다 오기 때문에, 1초마다 heartbeat를 보내면 PC는 **3초 동안 아무 메시지도 없을 때** 연결이 죽었다고 빠르게 판단할 수 있습니다.

---

## 3. PC 쪽 검증 규칙 (`radar_ros2_pc/scan_schema.py`)

PC는 받은 메시지를 그대로 믿지 않고 아래 규칙으로 검사합니다. 잘못된 데이터가 분석·화면에 섞이는 것을 막기 위해서입니다.

```mermaid
flowchart LR
    A["JSON 수신"] --> B{"형식·버전<br/>맞음?"}
    B -->|"아니요"| X["거부<br/>이유 기록"]
    B -->|"예"| C{"11칸·각도·<br/>번호 정상?"}
    C -->|"아니요"| X
    C -->|"예"| D["순서 정렬<br/>범위 밖 → 무효"]
    D --> E["/scan 발행"]
```

| 조건 | 결과 |
| --- | --- |
| `type` / `schema_version` 이 다름, 필수 항목 없음 | 거부 (`not_a_scan`, `schema_version`, `missing_field`) |
| `geometry.count`, `sample_count`, `len(samples)` 가 11이 아님 | 거부 `sample_count` |
| `sample_index` 가 범위 밖 / 중복 | 거부 `bad_index` / `duplicate_index` |
| `angle_deg` 가 `시작각 + i×간격` 과 0.5° 넘게 다름 | 거부 `angle_mismatch` |
| `scan_id` 가 같은 세션에서 이미 받은 번호 이하 | 거부 `duplicate_scan_id` |
| 칸 순서가 뒤섞임 | 받아들이고 `sample_index` 기준으로 재정렬 |
| `complete: false` (빠진 칸 있음) | 받아들이고 빠진 칸은 무효(`NaN`) |
| `valid: true` 인데 거리가 0.02–2.0 m 밖 | 그 칸만 무효 처리 (`too_near`/`too_far`) |

**LaserScan 거리 표현 (ROS 표준 REP 117):** 유효 → 미터 값. `echo_timeout`, `too_far` → `+inf` (범위 안에 물체 없음). `too_near` → `-inf` (너무 가까움). 그 외 → `NaN` (측정 자체 실패).
→ ROS 표준 규칙을 따랐기 때문에 RViz2 등 다른 ROS 도구가 무효값을 올바르게 해석합니다.
