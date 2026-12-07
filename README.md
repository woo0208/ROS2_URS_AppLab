# 초음파 레이더 → ROS 2 (Arduino UNO Q) — 최종 구현 보고서

<!-- 원본 맨 위에 있던 실제 화면 이미지를 쓰려면: 경로를 넣고 이 줄과 아래 화살표 줄을 지우세요.
![실제 보드 실시간 화면 (2026-12-04)](여기에_이미지_경로)

> 위 화면은 시뮬레이션이 아니라 **실제 보드가 Wi-Fi로 보낸 측정값**입니다. 빨간 원이 가장 가까운 물체이고,
> 아래 글자는 "위험: 0.42 m, +45° 방향"이라는 뜻입니다.
-->

**한 줄 요약:** 작은 모터 위에 올린 초음파 센서가 좌우로 고개를 돌리며 주변 물체까지의 거리를 잽니다.
보드는 이 값을 로봇 소프트웨어 표준(ROS 2) 형식으로 Wi-Fi에 내보냅니다. PC는 그 값을 받아 위험한지, 물체가
다가오는지 판단하고, 화면에 레이더처럼 그리고, 파일로 저장합니다.

| 핵심 결과 | 값 |
| --- | --- |
| 실제 보드 → PC 실시간 전송 (2026-12-04) | 20분 동안 스캔 **935개**, 끊김 없음 (초당 약 0.8회) |
| 정밀 측량 모드 실측 (2026-12-07) | 36분 동안 스캔 **459개**, 매번 51개 방향 전부 수신, 놓친 스캔 0개 |
| 자동 테스트 (58개, 하드웨어 없이) | 12/2 전부 통과. 12/7 최종본은 48개 통과, PC 내부 통신 시험 10개는 WSL 설정 때문에 실패 ([§8.3](#83-자동-테스트)) |
| 통신 방식 / 언어 | ROS 2 표준 통신(DDS) 하나만 사용 / ROS 2 노드는 모두 C++ |

---

## 목차

1. [무엇을 만들었나요?](#1-무엇을-만들었나요)
2. [어떻게 동작하나요?](#2-어떻게-동작하나요)
3. [왜 이렇게 만들었나요?](#3-왜-이렇게-만들었나요)
4. [하드웨어 연결](#4-하드웨어-연결)
5. [실행 방법](#5-실행-방법)
6. [화면 읽는 법 (RViz2)](#6-화면-읽는-법-rviz2)
7. [정밀 측량 모드](#7-정밀-측량-모드)
8. [검증 결과](#8-검증-결과)
9. [문제 해결](#9-문제-해결)
10. [한계와 앞으로 할 일](#10-한계와-앞으로-할-일)
11. [폴더 구성과 상세 문서](#11-폴더-구성과-상세-문서)
12. [용어 풀이](#12-용어-풀이)

---

## 1. 무엇을 만들었나요?

박쥐나 자동차 후방 주차 센서처럼, 소리의 메아리로 거리를 재는 **간이 레이더**입니다.

![위에서 본 스캔 범위와 위험도 구역](docs/images/01_scan.png)

- **초음파 센서(HC-SR04)** 가 **서보모터(SG90)** 위에서 좌우 75°를 부채꼴로 훑으며 2 cm ~ 2 m 거리를 잽니다.
- **Arduino UNO Q** 보드에는 칩이 두 개 있습니다. **MCU(STM32)** 는 모터와 센서를, **Linux 컴퓨터(Qualcomm)** 는
  네트워크와 ROS 2를 맡습니다.
- **PC**(Windows 11 + WSL2 Ubuntu 24.04 + ROS 2 Jazzy)가 하는 일:
  - **위험도 판단**: 가장 가까운 물체의 거리로 위험 / 주의 / 안전을 정함
  - **접근 감지**: 같은 방향의 거리가 연속으로 줄어들면 "다가오는 중(APPROACHING)"
  - **표시와 기록**: **RViz2** 에 레이더 화면을 그리고, 모든 측정값을 CSV 파일로 저장

| 모드 | 간격 | 방향 수 | 한 번 훑는 시간 | 용도 |
| --- | --- | --- | --- | --- |
| 감시 (기본) | 15° | 11 | 약 1.3초 | 다가오는 물체 감시 |
| 정밀 측량 ([§7](#7-정밀-측량-모드)) | 3° | 51 | 약 4.7초 | 움직이지 않는 장면 그리기 |

---

## 2. 어떻게 동작하나요?

### 2.0 전체 시스템 블록도

<img width="1672" height="941" alt="image" src="https://github.com/user-attachments/assets/4a3741db-25c9-412a-a513-9fad6ff761c0" />


### 2.1 데이터가 흘러가는 길

![센서에서 PC 화면까지 데이터 흐름](docs/images/02_data_flow.png)

| 단계 | 하는 일 |
| --- | --- |
| ① 센서·서보 | 서보가 각도를 바꾸고, 초음파 센서가 그 방향의 거리를 잼 |
| ② MCU | 메아리 시간을 mm로 바꾸고 한 바퀴씩 묶어 보관. PC나 네트워크가 꺼져 있어도 측정을 계속함 |
| ③ 보드 Linux | 완성된 스캔을 ROS 2 표준 메시지(`/scan`)로 바꿔 Wi-Fi로 내보냄 |
| ④ PC | 가장 가까운 물체, 위험도, 접근 여부를 계산 |
| ⑤ RViz2·CSV | 레이더 화면을 그리고 모든 값을 파일로 남김 |

### 2.2 측정 한 번에 일어나는 일

![초음파 거리 측정 원리와 시간 간격](docs/images/03_measure.png)

- 메아리가 없거나 범위(2 cm ~ 2 m)를 벗어나면 **"측정 실패"로 표시합니다.** 0 m로 바꾸면 "바로 앞에 물체가
  있다"는 거짓 위험 신호가 되기 때문입니다.
- 85 ms 간격은 앞뒤 초음파가 섞이지 않게 하기 위한 것입니다.
- 마지막 각도까지 재면 서보가 처음 위치(왼쪽 75°)로 돌아가고, 한 바퀴(스캔)가 완성됩니다.

---

## 3. 왜 이렇게 만들었나요?

### 3.1 설계 선택

| 선택 | 이유 |
| --- | --- |
| 측정은 MCU, 통신은 Linux | 초음파 측정에는 마이크로초 단위 정확도가 필요한데, 여러 프로그램을 번갈아 실행하는 Linux는 이를 보장하지 못함 |
| WebSocket 대신 DDS | 전용 수신 프로그램 없이 ROS 2만 있으면 바로 받음 (`ros2 topic echo /scan`). 대신 Windows/WSL에서는 네트워크 설정이 필요함 ([§5.3](#53-처음-한-번-pc-네트워크-설정)) |
| 모두 C++ | MCU와 보드가 같은 통신 규격 코드(`sketch/urs_protocol.hpp`)를 공유해 규격이 어긋나지 않음 |

### 3.2 왜 Docker를 썼나요?

**보드의 운영체제와 ROS 2가 맞지 않기 때문입니다.**

| | 운영체제 | ROS 2 Jazzy 설치 |
| --- | --- | --- |
| UNO Q 보드 | **Debian** | 공식 설치 패키지가 없음. 소스 코드부터 직접 빌드해야 함 |
| PC (WSL2) | **Ubuntu 24.04** | 공식 설치 패키지로 바로 설치 |

Docker 없이 쓰려면 보드를 새로 준비할 때마다 ROS 2를 직접 빌드하고 필요한 라이브러리를 Debian에 맞춰야 합니다.
**Docker** 는 프로그램을 필요한 환경째 **하나의 상자(컨테이너)** 에 담아 실행하는 도구입니다. 그래서 Debian 보드
위에 Ubuntu 24.04와 ROS 2가 든 공식 상자(`ros:jazzy-ros-base`)를 올리고, 그 안에서 radar_node를 실행합니다.
한 번 만들어 둔 설정(`board/Dockerfile`)으로 매번 같은 환경이 만들어집니다.

**단점:** 이미지가 약 900 MB라 보드 저장공간(9.8 GB)을 많이 쓰고([§9](#9-문제-해결)), 첫 빌드가 오래 걸립니다.


> **오해 주의:** Docker는 데이터가 거쳐 가는 통신 경로가 아니라 radar_node가 사는 **집** 입니다.

---

## 4. 하드웨어 연결

![HC-SR04, SG90, UNO Q 배선도](docs/images/04_wiring.png)

| 장치 | UNO Q 연결 |
| --- | --- |
| HC-SR04 TRIG (발사 신호) | **D7** |
| HC-SR04 ECHO (반사 신호) | ECHO → 2.2 kΩ → **D8**, D8 → 3.3 kΩ → GND (5 V 신호를 약 3.0 V로 낮춤) |
| HC-SR04 VCC / GND | 5 V, GND. 전원이 없으면 모든 방향이 측정 실패로 나옵니다 |
| SG90 신호선 | **D9** (하드웨어 PWM, 1000–2000 µs) |
| SG90 전원 | 안정적인 별도 5 V 전원. GND는 UNO Q·HC-SR04와 공통으로 연결 |

- **저항을 빼면 안 됩니다.** ECHO 출력은 5 V인데 MCU 입력은 3.3 V 기준이라, 그대로 연결하면 보드가 손상될 수
  있습니다. 저항 값은 이전 프로젝트 문서 기준이며, 이번 작업 중 배선을 눈으로 다시 확인하지는 않았습니다.
- **서보 전원은 따로 씁니다.** 서보가 움직일 때 순간적으로 전류를 많이 써서 보드 전원을 흔들 수 있습니다.
- 핀, 각도, 시간 설정은 모두 `sketch/radar_config.h`에 있습니다. 서보가 반대로 돌면 `kReverseServo = true`로
  바꿉니다.

---

## 5. 실행 방법

### 5.1 보드 (UNO Q)

1. 이 저장소를 보드의 `~/ArduinoApps/radar-ros2`에 복사합니다.
2. App Lab에서 **Radar ROS 2 Stream** 을 열고 **Run** 을 누릅니다. 서보가 움직이기 시작합니다.
3. 보드 셸에서 **한 줄씩** 입력합니다.

```bash
cd ~/ArduinoApps/radar-ros2
bash scripts/board_ros2.sh build            # 처음 한 번만: Docker 이미지 만들기
bash scripts/board_ros2.sh check-firmware   # "Firmware RPC OK: 150 deg / 15 deg / 11 samples" 가 나오면 정상
bash scripts/board_ros2.sh run              # 측정값을 Wi-Fi로 내보내기 시작 (Ctrl+C로 종료)
```

- 측정 중에는 `run` 창을 닫지 마세요. 다른 작업은 새 ssh 창에서 합니다.
- 보드에도 기록을 남기려면 `run` 뒤에 `--ros-args -p csv_path:=/data/radar.csv`를 붙입니다 (`board/data/`에 저장).

### 5.2 PC (WSL2 Ubuntu 24.04)

```bash
cd ~/radar-ros2
bash scripts/setup_pc.sh           # 처음 한 번: 빠진 프로그램 설치 (sudo 필요, --check를 붙이면 목록만 보기)
bash scripts/build_pc.sh --clean   # 처음 한 번: 빌드
bash scripts/run_pc.sh             # 실행: RViz2 화면이 뜨고 CSV가 pc/data/ 에 저장됨 (Ctrl+C로 종료)
```

보드를 찾지 못하면 `bash scripts/run_pc.sh --peer <보드 IP>`로 주소를 직접 알려 줍니다.

### 5.3 처음 한 번: PC 네트워크 설정

보드와 PC는 같은 공유기에 있어야 합니다. 게스트 Wi-Fi처럼 기기끼리 막아 둔 네트워크에서는 동작하지 않습니다.

1. **WSL mirrored 모드**: `%UserProfile%\.wslconfig` 파일에 아래를 적고, PowerShell에서 `wsl --shutdown` 후 WSL
   터미널을 다시 엽니다.
   ```ini
   [wsl2]
   networkingMode=mirrored
   ```
2. **방화벽 허용**: 관리자 PowerShell에서 ROS 2가 쓰는 UDP 포트(도메인 0: 7400–7600)를 엽니다.
   ```powershell
   New-NetFirewallHyperVRule -Name ROS2-DDS-WSL -DisplayName "ROS 2 DDS UDP for WSL" -Direction Inbound `
     -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -Protocol UDP -LocalPorts 7400-7600 -Action Allow
   ```

### 5.4 하드웨어 없이 돌려 보기

실제 보드용 radar_node에 가짜 MCU(`mcu_sim`)를 붙여 같은 경로로 시험합니다.

| 명령 | 데이터 | 화면 표시 |
| --- | --- | --- |
| `bash scripts/run_pc.sh --mock` | 만든(합성) 데이터: 물체가 다가왔다가 멀어짐 | `MOCK DATA` |
| `bash scripts/run_pc.sh --replay docs/evidence/powered_capture_2_long.json` | 실제 보드에서 **녹화한** 45개 스캔 | `RECORDED REPLAY` |

> 주의: WSL mirrored 모드에서는 이 두 명령이 데이터를 받지 못합니다 ([§10](#10-한계와-앞으로-할-일)).
> 실제 보드 연결은 영향이 없습니다.

---

## 6. 화면 읽는 법 (RViz2)

![RViz2 화면 요소 설명](docs/images/05_rviz_guide.png)

**실제로 잰 값만 점으로 그립니다.** 없는 값을 채우거나 옮기지 않습니다.

| 번호 | 보이는 것 | 뜻 |
| --- | --- | --- |
| 1 | 밝은 하늘색 점 | 이번 스캔에서 잰 거리. 측정에 실패한 방향은 점이 없음 |
| 2 | 작고 흐린 회청색 점 | 이전 9번의 스캔 (오래될수록 작고 흐림) |
| 3 | 점을 둘러싼 원 | 가장 가까운 물체. 초록 = 안전, 노랑 = 주의, 빨강 = 위험 |
| 4 | 바깥쪽 자홍색 짧은 화살표 | 그 방향에서 물체가 다가오는 중 |
| 5 | 붉은 선 / 노란 선 / 회색 선 호 | 0.5 m 위험 / 1.0 m 주의 / 2.0 m 최대 거리 |
| 6 | 아래 글자 | 위험, 가장 가까운 물체 0.42 m, 왼쪽 45° / 11방향 모두 측정 성공 / 보드와 연결됨 |

`UNKNOWN NO DATA`가 나오면 데이터가 끊긴 것입니다. 이유가 함께 표시됩니다.

---

## 7. 정밀 측량 모드

**3° 간격(51방향)** 으로 천천히 훑어 주변을 선처럼 그립니다. 움직이지 않는 장면에 씁니다.

![감시 모드와 정밀 측량 모드 비교](docs/images/06_survey_compare.png)

**실측 결과 (2026-12-07)**

| 실제 보드 측량 모드 (RViz2) | 20번 훑은 데이터로 그린 지도 |
| --- | --- |
| ![측량 모드 RViz2](docs/evidence/survey/rviz_survey_live.png) | ![측량 지도](docs/evidence/survey/survey_live.png) |

오른쪽 지도(`scripts/survey_map.py`): **(a)** 모든 측정점과 방향별 중앙값 윤곽선, **(b)** 물체 방향 추정값,
**(c)** 점유 격자(흰색 = 빈 공간, 검은색 = 물체)

**켜는 방법**
1. 저장소를 하나 더 복사합니다(예: `~/ArduinoApps/radar-ros2-survey`).
2. 복사본에서 `sketch/radar_config.h`의 `#define RADAR_STEP_DEG 15`를 `3`으로, `app.yaml`의 `name:`을 다른 이름으로
   바꿉니다.
3. App Lab에서 이 App을 Run합니다.
4. 보드에서 `check-firmware`를 실행해 `150 deg / 3 deg / 51 samples`를 확인한 뒤 `run`을 실행합니다.
5. PC에서 `bash scripts/run_pc.sh --survey`를 실행합니다.

**물리적 한계:** 초음파는 15–30° 폭으로 퍼지고 가장 가까운 메아리 하나만 돌려줍니다. 그래서 간격을 촘촘히 해도
작은 물체는 넓은 호로 보이고, 비스듬한 매끈한 벽은 안 보일 수 있습니다. 정답 위치를 아는 합성 장면에서는 점유
격자가 물체 위치를 1 cm 이내로 찾았습니다.

자세한 절차: [docs/SURVEY_EXPERIMENT.md](docs/SURVEY_EXPERIMENT.md)

---

## 8. 검증 결과

**실물** 결과와 **시뮬레이션** 결과를 섞지 않고 구분했습니다. 상세 기록: [docs/TEST_REPORT.md](docs/TEST_REPORT.md)

### 8.1 실제 보드 + Wi-Fi (실물)

| 날짜 | 시험 | 결과 |
| --- | --- | --- |
| 2026-12-04 | 보드에서 Docker 이미지 빌드 + 자동 테스트(CTest) | 통과 |
| 2026-12-04 | `check-firmware` (MCU 응답 규격) | `150 deg / 15 deg / 11 samples` 정상 |
| 2026-12-04 | 보드 → PC Wi-Fi 실시간 전송과 RViz2 화면 | 초당 0.80회, 약 20분 동안 스캔 935개, **빈틈 없음** |
| 2026-12-07 | 정밀 측량 모드 (3°, 51방향) | 36분 동안 스캔 459개, 주기 4.74초로 일정, **놓친 스캔 0개**, 유효 측정 95.6% |

### 8.2 녹화 데이터 재생 / 합성 데이터 (시뮬레이션)

<img width="900" height="500" alt="ROS2 작동 영상" src="https://github.com/user-attachments/assets/a835c7de-c397-41d2-b486-baeee05762b0" />

- 실제 보드에서 녹화한 45개 스캔 재생: 전체 흐름 정상 ([화면](docs/evidence/rviz/rviz_dds_only_replay.png))
- 합성 데모(접근 → 위험 → 멀어짐, 측정 실패 섞임): 위험도·접근 판정 정상 ([화면](docs/evidence/rviz/rviz_dds_only_mock.png))

### 8.3 자동 테스트

`bash scripts/test_pc.sh` 하나로 분석 로직, CSV, 화면 마커, 통신 규격, 녹화 재생, 통신 끊김·복구를 시험합니다.

| 시점 | 결과 |
| --- | --- |
| 2026-12-02 (WSL NAT 모드) | **12/12 묶음, 58개 시험 모두 통과** ([기록](docs/evidence/dds_only/test_pc_summary.txt)) |
| 2026-12-07 (최종 병합본, WSL mirrored 모드) | 빌드 성공, 7/12 묶음, 58개 중 48개 통과 ([기록](docs/evidence/final/test_pc_summary_20261207.txt)) |

**실패한 10개의 원인:** 모두 두 노드를 **같은 PC 안에서** 띄워 주고받는 시험입니다. 12/2에 전부 통과했던 병합 전
커밋(`0609be9`)도 지금 PC에서는 같은 5개 묶음이 실패하고 하나가 더 실패했습니다. 따라서 병합 때문이 아니라
mirrored 모드에서 PC 내부 통신이 막히는 환경 문제입니다. 실제 보드와 PC 사이의 통신은 실물로 확인했습니다.

---

## 9. 문제 해결

| 증상 | 원인과 조치 |
| --- | --- |
| PC 화면에 `NO DATA`, `/scan`이 안 보임 | ① 보드에서 `board_ros2.sh run`이 실행 중인지 (`docker ps`에 `board-radar-run-...`) ② WSL mirrored 모드와 방화벽 ([§5.3](#53-처음-한-번-pc-네트워크-설정)) ③ 보드와 PC가 같은 네트워크인지 ④ 그래도 안 되면 `run_pc.sh --peer <보드 IP>` |
| `Router socket unavailable` | App Lab에서 App이 실행 중이 아님. Run을 누름 |
| `check-firmware` 실패 또는 각도 값이 다름 | 보드에 옛 펌웨어가 남아 있음. App Lab에서 Run을 다시 누름 |
| 모든 방향이 측정 실패 | 센서 전원(5 V)이나 TRIG(D7)/ECHO(D8) 배선 확인 |
| App Lab 빌드 `undefined reference` 오류 | 보드 저장공간 부족(96%에서 발생). `df -h /`로 확인하고 `docker builder prune -f`, 그다음 `rm -rf ~/ArduinoApps/<App 폴더>/.cache` 후 Run |
| 보드 노드 `cannot open CSV` | Docker를 직접 실행해 `board/data`가 root 소유가 됨. `rmdir board/data && mkdir board/data` 후 항상 `board_ros2.sh`로 실행 |
| 여러 줄 붙여 넣은 명령이 일부 사라짐 | 앞 명령이 뒤 줄을 입력으로 가져감. **한 줄씩** 입력 |
| RViz 글자 순서가 이상함 | 화면을 돌린 경우. File → Recent Configs → radar.rviz로 다시 열기 (저장 안 함) |

**개발 중 코드로 해결한 문제**

| 문제 | 원인 | 해결 |
| --- | --- | --- |
| RViz에 아무것도 안 보임 | 보내는 쪽은 Best Effort, RViz는 Reliable로 요청해 서로 맞지 않음 | 표시 설정을 Best Effort로 맞춤 |
| 측량 모드를 넣자 빌드 오류 | 51방향을 기록할 비트가 32개뿐이었음 | 64비트로 늘림 |
| 측량 모드에서 점이 깜빡임 | 점은 3초 뒤 사라지는데 한 번 훑는 데 4.7초가 걸림 | 측량 모드에서는 10초 유지 |

---

## 10. 한계와 앞으로 할 일

**아직 확인하지 못한 것**
- 손을 특정 방향에 대고 화면의 방향이 맞는지 보는 **방향 확인 시험** 은 실물로 아직 하지 않았습니다.
- App을 멈췄다가 다시 켤 때의 끊김·복구는 자동 테스트(가짜 통신 끊김)로만 확인했습니다.
- 측량 모드의 정확도는 합성 장면으로만 확인했습니다. 실물에서 물체 위치를 줄자로 재지는 않았습니다.
- 센서 배선(전압 분배 저항)은 눈으로 다시 확인하지 않았습니다.
- WSL mirrored 모드에서는 PC 내부 전용 모드(`--mock`, `--replay`, 일부 자동 테스트)의 통신이 막힙니다. 해결책은
  정리해 두었지만 아직 적용하지 않았습니다 ([SURVEY_EXPERIMENT.md](docs/SURVEY_EXPERIMENT.md#known-issue-pc-only-2026-12-04)).

**센서 자체의 한계**
- 2 m까지만 잽니다. 천, 스펀지처럼 소리를 흡수하는 물체나 비스듬한 매끈한 면은 잘 안 보입니다.
- 한 번 훑는 데 1.3초가 걸려서 빠르게 움직이는 물체는 놓칠 수 있습니다.

**다음 계획**
- 부저와 LED 근접 경보: 가까워질수록 삐 소리가 빨라지고, 10 cm 이내면 계속 울림 (MCU에서 직접 제어)
- RViz에서 점을 선으로 잇기, 최근 2–3번의 스캔 합치기
- 펌웨어를 다시 올리지 않고 각도 간격(15° / 10° / 3° 등)을 바꾸는 기능

---

## 11. 폴더 구성과 상세 문서

| 폴더 / 파일 | 내용 |
| --- | --- |
| `sketch/` | MCU 펌웨어 (C++). `radar_config.h` = 핀·각도·시간 설정 |
| `board/` | 보드 Linux 쪽: `Dockerfile`, `docker-compose.yml`, ROS 2 노드 `radar_node` |
| `pc/ros2_ws/src/radar_ros2_pc/` | PC 분석 노드 `obstacle_monitor`, RViz 설정, 실행(launch) 파일, 테스트 |
| `python/main.py` | App Lab이 App을 켜 두기 위한 최소 프로그램 (데이터는 지나가지 않음) |
| `scripts/` | 설치·빌드·실행·테스트 스크립트, 측량 분석 `survey_map.py` |
| `docs/` | 상세 문서, 설명 그림(`docs/images/`), 증거 자료(`docs/evidence/`) |

| 문서 | 내용 |
| --- | --- |
| [docs/PROJECT_REPORT.md](docs/PROJECT_REPORT.md) | 상세 설계, 알고리즘, 단계별 변경 기록 (영문) |
| [docs/TEST_REPORT.md](docs/TEST_REPORT.md) | 실행한 시험과 실행하지 못한 시험의 증거 (영문) |
| [docs/PROTOCOL.md](docs/PROTOCOL.md) | MCU↔보드 통신 규격, ROS 2 토픽, 녹화 파일 형식 (영문) |
| [docs/SURVEY_EXPERIMENT.md](docs/SURVEY_EXPERIMENT.md) | 정밀 측량 모드 실험 절차와 결과 (영문) |
| [docs/PROJECT_REPORT02.md](docs/PROJECT_REPORT02.md) | 2026-12-02 발표용 보고서 (그 시점의 WebSocket 구조 기준) |

**ROS 2 토픽 요약**

| 토픽 | 보내는 쪽 | 내용 |
| --- | --- | --- |
| `/scan` | 보드 radar_node | 방향별 거리 (`sensor_msgs/LaserScan`, 실패는 NaN) |
| `/radar/scan_info` | 보드 radar_node | 스캔 번호, 유효 개수, 원래 mm 값, 주기 |
| `/radar/connection_status` | 보드 radar_node | 보드 노드↔MCU 연결 상태 |
| `/radar/markers` | PC obstacle_monitor | RViz 화면 그림 |
| `/radar/risk_level`, `/radar/approach_status`, `/radar/min_distance`, `/radar/obstacle_alert` | PC obstacle_monitor | 위험도, 접근 여부, 최소 거리, 종합 경보 |

---

## 12. 용어 풀이

| 용어 | 뜻 |
| --- | --- |
| MCU | 모터·센서를 정밀한 타이밍으로 직접 제어하는 작은 칩 |
| ROS 2 | 로봇 소프트웨어의 사실상 표준 도구 모음 |
| 노드 / 토픽 | 노드 = ROS 2 프로그램 하나, 토픽 = 노드끼리 데이터를 주고받는 이름 붙은 채널 (예: `/scan`) |
| DDS | ROS 2가 내부에서 쓰는 통신 방식. 같은 네트워크의 노드를 자동으로 찾아 연결함 |
| QoS | 통신 품질 설정. Best Effort = 빠르게, 가끔 놓쳐도 됨 / Reliable = 반드시 전달 |
| RViz2 | ROS 2의 시각화 프로그램 |
| WSL2 / mirrored 모드 | Windows 안에서 Linux를 쓰는 기능 / WSL이 PC와 같은 네트워크 주소를 쓰게 하는 설정 |
| App Lab | UNO Q용 개발 도구. Run을 누르면 펌웨어를 올리고 App을 실행 |
| Arduino Router | 보드 안에서 MCU와 Linux 프로그램을 이어 주는 통신 프로그램 |
| NaN | "값 없음"을 뜻하는 숫자 표기. 측정 실패를 0과 구분하기 위해 씀 |
