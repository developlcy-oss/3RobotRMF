# 3RobotRMF · Waffle 다중 로봇 군집 관제

TurtleBot3 Waffle Pi 4대를 Open-RMF로 동시에 관제하는 팀 프로젝트입니다.
출발점은 **2026-12-18 실물 4대 군집 주행에 성공한 소스**([`waffle-mpx-lyrical/`](waffle-mpx-lyrical/))이고,
여기에 배터리 기반 복귀·충전, 위치·배터리 UI, 편대 주행을 더합니다.

- 실행 방법: [`waffle-mpx-lyrical/Script Bash/README.md`](waffle-mpx-lyrical/Script%20Bash/README.md)
- 새 PC·새 로봇 세팅 (AI 지시문 포함): [`waffle-mpx-lyrical/Script Bash/SETUP_GUIDE.md`](waffle-mpx-lyrical/Script%20Bash/SETUP_GUIDE.md)

## 0. 기한

| 기간 | 목표 |
|---|---|
| 12/29 ~ 1/5 (예상) | 아래 1~4 완료, 4대 실물 시연 |

## 1. TurtleBot3 하드웨어 구성

**카메라 + 매니퓰레이터를 단 Waffle Pi 4대** (카메라는 로봇끼리 서로의 위치를 특정하는 데 사용 예정)

| 부품 | 모델 | 연결 |
|---|---|---|
| 차체 | TurtleBot3 Waffle Pi + Raspberry Pi | |
| 제어 보드 | OpenCR (바퀴·팔 다이나믹셀, IMU, 배터리 전압) | `/dev/ttyACM0` |
| 라이다 | LDS-03 (COIN-D4) | `/dev/ttyUSB0` |
| 팔 | OpenMANIPULATOR-X | OpenCR 다이나믹셀 버스 (바퀴와 같은 버스) |
| 카메라 | RealSense D435 (전방) | Pi USB 3 |

현재 로봇 배정 (`Script Bash/rmf_real_env.bash`의 `ROBOT_TABLE`):

| 이름 | Pi | ROS_DOMAIN_ID | 출발 방 (arena_1216) |
|---|---|---|---|
| waffle1 | `pa22@pa22.local` | 59 | 왼쪽 위 |
| waffle2 | `pa3rpi.local` | 60 | 오른쪽 위 |
| waffle3 | `pa05@pa05.local` | 61 | 오른쪽 아래 |
| waffle4 | `june@papimon.local` | 62 | 왼쪽 아래 |

실물에서 확인한 주의 사항:

- **라이다 방향은 4대 통일** (0° = 차체 정면, 팔·카메라 쪽). 소프트웨어 각도 보정은 쓰지 않습니다.
- 팔·카메라 마운트가 라이다에 5~10 cm로 찍혀 Nav2가 막혔음 → 관제 쪽 `scan_filter.py`가 **12 cm 이내 점을 제거**해서 Nav2에 넘깁니다.
- **팔과 바퀴가 같은 다이나믹셀 버스**라, 모터 하나가 오류(`There is no status packet`)에 걸리면 바퀴 제어까지 꺼집니다.
  브링업 전에 **팔을 접힌 기본 자세**로 두고, 배터리를 충분히 충전합니다. 오류가 나면 **OpenCR 전원을 껐다 켜야** 풀립니다.

## 2. SLAM·Nav2 파라미터

**Cartographer(SLAM)는 쓰지 않습니다.** 경기장 지도는 미리 만든 `arena_1216_final`(4.50 × 3.83 m, 2.5 cm 격자)을 고정해서 씁니다.

| 항목 | 현재 구성 |
|---|---|
| 지도 | `lessons/19-open-rmf/maps/arena_1216_final.yaml` (4대 공용) |
| 위치 추정 | AMCL, 로봇마다 하나. 출발 위치는 `initial_pose.py`가 자동 입력 |
| Nav2 실행 위치 | **로봇마다 한 세트, 관제 PC에서** (Pi는 브링업만). Docker가 있으면 Docker, 없으면 apt Nav2 |
| 경로 추종 | **MPPI** (`nav2_mppi_controller`) |
| 경로 그래프 | `lab_arena.yaml`: 방 4개(home1~4, goal1~4) + 통로 4개(north/east/south/west, 통로마다 mutex N/E/S/W) |

현재 MPPI·Nav2 값 (`turtlebot3_manipulation_bringup/config/nav2.yaml`):

| 파라미터 | 값 | 비고 |
|---|---|---|
| `controller_frequency` | 20 Hz | 4대 동시 실행 시 `Control loop missed` 경고가 나온 적 있음 |
| `time_steps` / `model_dt` / `batch_size` | 56 / 0.05 s / 2000 | 예측 2.8 s. 관제 PC 부하에 직결 |
| `vx_max` / `vx_min` / `wz_max` | 0.26 / -0.20 m/s / 1.9 rad/s | 속도 평활기 `max_velocity` [0.26, 0, 1.82] |
| footprint | 앞 0.125 m, 뒤 0.205 m, 옆 0.16 m | |
| `inflation_radius` | 0.70 m (local·global) | 방 사이 통로가 약 0.65~0.73 m라 큼 |
| `xy_goal_tolerance` / `yaw_goal_tolerance` | 0.25 m / 0.25 rad | |

**최적화할 것 (MPPI 기준)**

- [ ] 4대 동시 실행 부하: `batch_size`·`time_steps`를 줄여도 주행 품질이 유지되는지 (`Control loop missed` 제거)
- [ ] 좁은 통로 통과: `inflation_radius`와 MPPI 장애물 비용(critic) 가중치 조정
- [ ] 도착 판정: 목표 허용 오차 0.25 m / 0.25 rad가 통로 점유 해제 시점에 맞는지
- [ ] 편대 주행 간격 유지에 맞는 속도 상한 (4번 상화 작업과 협의)

## 3. 네트워크 구성

**KANT_PA1_15F** (과거 RMF 실물 주행에 성공한 Wi-Fi)를 그대로 쓰고, ROS_DOMAIN_ID도 기존과 같게 둡니다.

| 대상 | ROS_DOMAIN_ID | 비고 |
|---|---|---|
| RMF 관제 (관제 PC) | **31** | 팀 공용 번호. 다른 팀 관제와 섞이지 않게 격리되어 있음 (아래) |
| waffle1 ~ waffle4 | **59, 60, 61, 62** | 로봇마다 다르게. 같은 Wi-Fi의 다른 팀과도 겹치지 않게 |

지금 구성이 네트워크에 의존하는 방식 (별도 공유기·핫스팟으로 바꿀 때 지켜야 할 조건):

- **관제 격리**: 관제 PC는 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` + `ROS_STATIC_PEERS=<우리 Pi IP들>`로
  "이 PC + 우리 Pi"하고만 통신합니다. 그래서 도메인 31을 다른 팀과 같이 써도 서로 안 보입니다.
- **Pi 주소는 이름(`*.local`, mDNS)으로 찾아 IP로 바꿉니다.** 새 네트워크에서도 `getent ahostsv4 <이름>.local`이 IP를 돌려줘야 합니다.
- **멀티캐스트에 기대지 않습니다.** Wi-Fi 멀티캐스트가 불안정해서 Nav2가 Pi를 못 찾은 적이 있어, Pi 주소를 직접 지정합니다.
- **SSH 키 접속**: 관제 PC가 각 Pi에 비밀번호 없이 SSH로 들어가 브링업을 켜고 끕니다 (`ssh-copy-id`).

| 방안 | 장점 | 확인할 것 |
|---|---|---|
| KANT_PA1_15F (현재) | 검증됨 | 다른 팀 트래픽, Pi가 다른 Wi-Fi에 붙는 문제 (`nmcli` 우선순위 고정) |
| 별도 공유기 | 트래픽 분리, 고정 IP 지정 가능 | mDNS(`.local`) 동작, 공유기의 클라이언트 간 통신 차단(AP isolation)이 꺼져 있는지 |
| 노트북 핫스팟 | 장비 추가 없음 | 4대 동시 접속 대역폭, 핫스팟의 클라이언트 간 통신 허용, 관제 PC가 핫스팟을 겸할 때 부하 |

## 4. 담당 역할

| 담당 | 작업 | 시작할 위치 (`waffle-mpx-lyrical/` 기준) |
|---|---|---|
| **창엽** | 성공한 RMF 제어 기반 코드 기본 뼈대 + 시뮬레이션 환경 개발 | `Script Bash/`, `lessons/19-open-rmf/` (`fleet.py`, `task.py`). Gazebo: `gazebo.bash`, `demo.py --gazebo --graph config/arena.yaml --map maps/arena_1216_final.yaml` |
| **지훈** | 배터리 + 로봇 위치 확인 UI 개발 | RViz 4대 중계 `fleet_view.py`, 웹 관제 `web/`, 위치·상태 기록 `record.py` |
| **상화** | 로봇 Task 코드 개발 (아래) | `task.py`(작업 요청), `fleet.py`(RMF 어댑터), `config/fleet.yaml`(배터리 설정) |

상화 작업 범위:

- 완충 후 자동 복귀 (완충 판정 기준 정의)
- 배터리 부족 시 해당 로봇은 복귀 명령을 받고 복귀 위치로 주행 (잔량 미달이면 충전 대기 위치 유지)
- 기존 주행 편대 합류 및 주행 간격 회복

**배터리 관련 현재 상태 (지훈·상화 공통 확인 필요)**

- OpenCR은 배터리 전압·잔량을 읽습니다 (`turtlebot3_manipulation_hardware/src/turtlebot3_manipulation_system.cpp:291-292`).
  하지만 지금 브링업 설정에는 **이 값을 ROS 토픽으로 내보내는 부분이 없습니다** (`hardware_controller_manager.yaml`에 배터리 브로드캐스터 없음).
  → 배터리 값을 쓰려면 **Pi 쪽 브링업에 발행 기능을 추가**해야 하고, Pi 4대 모두 다시 빌드해야 합니다.
- RMF 설정도 배터리를 계산하지 않습니다 (`config/fleet.yaml`: `account_for_battery_drain: false`, 고정 값 `battery_system`).
  충전 위치(`is_charger`)는 경로 그래프의 home1~4에 이미 지정되어 있습니다.

## 지금 바로 실행

```bash
cd waffle-mpx-lyrical && bash "Script Bash/real_check.bash"
```

```bash
bash "Script Bash/real_rmf.bash"
```

READY 뒤 다른 터미널에서:

```bash
bash "Script Bash/real_task.bash" rotate cw
```

자세한 배치·종료·문제 해결은 [Script Bash/README.md](waffle-mpx-lyrical/Script%20Bash/README.md),
처음 세팅은 [SETUP_GUIDE.md](waffle-mpx-lyrical/Script%20Bash/SETUP_GUIDE.md)를 보세요.
