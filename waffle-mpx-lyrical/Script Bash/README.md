# 실물 Waffle 군집 주행 (19강 · Open-RMF · arena_1216)

관제 PC 한 대에서 **Pi 브링업(SSH) → 로봇별 Nav2 → RViz → 위치 확인 → 주행 허용**까지 한 번에 실행합니다.
작업 지시는 두 번째 터미널에서 보냅니다.

| 파일 | 하는 일 |
|---|---|
| `real_check.bash` | 실행 전 점검. 빠진 설치와 해결 명령을 알려 줍니다 (아무것도 바꾸지 않음) |
| `real_rmf.bash` | 전체 실행 (터미널 1) |
| `real_task.bash` | 작업 보내기 (터미널 2) |
| `real_view.bash` | RViz와 중계 (`real_rmf.bash`가 자동으로 띄움) |
| `rmf_real_env.bash` | 공통 설정: 로봇 이름, 도메인, Pi 주소 |

## 1. 처음 한 번: 설치

**관제 PC** (Ubuntu, ROS 2 Lyrical). 저장소의 [19강 설치 가이드](../lessons/19-open-rmf/INSTALL.md) 2~3절(ROS, Open-RMF)을 마친 뒤:

```bash
sudo apt install ros-lyrical-nav2-msgs ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-rviz2
```

Nav2는 PC 이미지 `waffle-pc:lyrical`(`sim/Dockerfile.pc`)이 있으면 Docker에서, 없으면 이 PC에 설치된 것을 씁니다. 2026-12-18 실물 성공 때의 이미지로 돌리려면 `NAV2_IMAGE=isaac_ros_image:latest`를 붙입니다.

**각 로봇 Pi**: 이 저장소가 `~/git/waffle-mpx-lyrical` 또는 `~/waffle_mpx/src`에 있고 `colcon build`가 끝나 있어야 합니다
(Pi에서 평소 브링업이 되는 상태면 됩니다).

**Pi SSH 키 등록** (관제 PC 터미널에서, 로봇마다 한 번, 비밀번호는 직접 입력):

```bash
ssh-copy-id <사용자>@<Pi 이름>.local
```

**경로 그래프 복사본** (한 번):

```bash
cd lessons/19-open-rmf && cp config/arena.yaml lab_arena.yaml
```

## 2. 로봇 정보

`rmf_real_env.bash`의 `ROBOT_TABLE` 한 곳에서 관리합니다.

| 이름 | Pi ROS_DOMAIN_ID | Pi SSH | 브링업 |
|---|---|---|---|
| waffle1 | 59 | `pa22@pa22.local` | auto (스크립트가 SSH로) |
| waffle2 | 60 | `pa3rpi.local` | auto |
| waffle3 | 61 | `pa05@pa05.local` | auto |
| waffle4 | 62 | `june@papimon.local` | auto |

- **이번에 쓸 로봇만** `ROBOTS`로 고릅니다. 기본은 4대 전부입니다. 꺼져 있는 Pi가 있으면 빼고 실행하세요.
  ```bash
  ROBOTS="waffle2 waffle3" bash "Script Bash/real_rmf.bash"
  ```
- `manual` 로봇은 실행 중에 **Pi에서 직접 칠 한 줄**을 화면에 보여 줍니다. 켠 뒤 Enter를 누르면 계속합니다.
- `auto`로 바꾸려면 키 등록(`ssh-copy-id <Pi SSH>`) 후 표의 `manual`을 `auto`로 고칩니다.
- 로봇 이름은 `waffle1`~`waffle4`이고 **waffleN은 homeN 방에서 출발합니다.**
- 관제 도메인 31은 팀이 같이 써도 됩니다. 이 PC의 관제는 **이 PC와 표의 Pi하고만** 통신해서 다른 사람 관제와 섞이지 않습니다.

## 3. 로봇 배치

![출발 위치](../lessons/19-open-rmf/maps/start_positions.png)

| 이름 | 출발 방 (지도 원점 = 왼쪽 아래 구석) | 로봇 중심에서 벽 안쪽 면까지 |
|---|---|---|
| waffle1 / home1 | 왼쪽 위 | 왼쪽 벽 0.36 m, 위쪽 벽 0.36 m |
| waffle2 / home2 | 오른쪽 위 | 오른쪽 벽 0.31 m, 위쪽 벽 0.31 m |
| waffle3 / home3 | 오른쪽 아래 | 오른쪽 벽 0.34 m, 아래쪽 벽 0.36 m |
| waffle4 / home4 | 왼쪽 아래 | 왼쪽 벽 0.34 m, 아래쪽 벽 0.34 m |

로봇 정면(팔·카메라 쪽)이 **오른쪽 벽(지도 +x, 4.50 m 긴 벽과 나란한 방향)**을 보게 둡니다. 그림의 노란 띠가 정면입니다.

출발 위치는 방 모서리 쪽에 고정하고, 배터리도 이 자리에서 교체합니다. 거리는 로봇 중심(좌우 바퀴 축의 가운데)에서 잽니다.
지도에서 읽은 좌표이며, 실측과 Nav2 진입·회전은 아직 확인하지 않았습니다. 벽과 가까우니 처음에는 한 대로 확인하세요.

## 4. 실행

저장소 폴더에서:

```bash
bash "Script Bash/real_check.bash"
```

`모두 준비됐습니다`가 나오면 **터미널 1**:

```bash
bash "Script Bash/real_rmf.bash"
```

1. 로봇 주변을 비우고 **Enter** → auto 로봇은 SSH로 브링업, manual 로봇은 Pi에서 칠 명령이 나옵니다. 켠 뒤 **Enter**
   → Nav2, RViz가 차례로 뜹니다 (지도가 보여야 함).
2. RViz 툴바의 **2D Pose Estimate** 버튼(왼쪽부터 waffle1, waffle2, waffle3, waffle4)을 누르고,
   로봇 자리를 클릭한 채 로봇이 보는 방향으로 드래그합니다.
   - 버튼은 한 번 쓰면 풀립니다. **다시 찍을 때마다 버튼을 다시 누르세요.**
   - 스캔 점이 지도 벽선과 겹치면 맞은 것입니다. 지도가 좌우 대칭이라 반대편 방에 찍기 쉬우니 조심하세요.
3. 터미널에서 **Enter** → `위치 확인 통과` → **Enter** → `READY nav2 ...`

**터미널 2** (READY 뒤):

```bash
bash "Script Bash/real_task.bash" patrol goal2 --robot waffle2
bash "Script Bash/real_task.bash" patrol home2 --robot waffle2
bash "Script Bash/real_task.bash" cancel <작업 ID>
```

장소는 `home1`~`home4`(각 방 출발점), `goal1`~`goal4`(각 방 안 여유 지점)입니다. `room1`~`room4`는 경로가 지나는 통과 지점입니다. 방 사이 통로는 한 번에 한 대씩 지나갑니다.
**방 단위 회전** (각 로봇이 지금 있는 방에서 N칸, 로봇은 출발 자리 근처에 있어야 함):

```bash
bash "Script Bash/real_task.bash" rotate cw              # 시계방향 한 칸: home1 → home2 → home3 → home4 → home1
bash "Script Bash/real_task.bash" rotate ccw             # 반시계방향 한 칸
bash "Script Bash/real_task.bash" rotate cw --steps 2    # 두 칸 (대각선 방)
```

모의 주행에서 4대가 한 칸 31초에 교착 없이 끝났습니다(새 출발 위치. 두 칸은 다시 재지 않음). 로봇이 출발 자리에서 0.5 m 넘게 벗어나 있으면
보내지 않으니 `patrol homeN --robot waffleN`으로 먼저 돌려보내세요.

## 5. 종료

터미널 1에서 **Ctrl+C 한 번** → `관제가 멈췄습니다` → **`q`** → 정리 메시지가 끝날 때까지 기다립니다.
목표 취소 → 관제 → Nav2 → Pi 브링업 순서로 꺼집니다. RViz는 직접 닫습니다.
Ctrl+C를 여러 번 누르면 정리가 끊겨 Pi에 브링업이 남을 수 있습니다 (다음 실행 때 자동으로 정리됨).

## 6. 문제가 생기면

| 증상 | 확인 |
|---|---|
| `"map" ... does not exist` | 2D Pose Estimate를 아직 안 찍음 (찍기 전에는 정상) |
| `home_error` 0.35 m 초과 | 로봇이 출발 방에 있는지, RViz에서 그 방에 찍었는지 |
| 로봇 모델이 안 보임 | `lessons/19-open-rmf/runs/bringup_<이름>.log`에서 OpenCR·라이다 에러 |
| 목표를 받았는데 안 움직임 | Nav2 로그: Docker는 `docker logs nav2_<이름>`, 아니면 `runs/nav2_<이름>.log` |

참고:
- 로봇에 달린 팔·카메라 마운트가 라이다에 5~10 cm로 찍혀서, Nav2는 12 cm 안쪽 점을 지운 `/scan_filtered`를 씁니다
  ([scan_filter.py](../lessons/19-open-rmf/scan_filter.py)). 저장소의 `nav2.yaml`과 Pi 설정은 바꾸지 않습니다.
- 경로 그래프 좌표(`lab_arena.yaml`)는 지도에서 읽은 값입니다. 현장에서 RViz **Publish Point**로 실측해 고치면 더 정확합니다.

## 7. Isaac 시뮬레이션 (로봇 없이 같은 흐름 확인)

`SIM=1`을 붙이면 Pi 대신 **Isaac Sim 6.2(Docker)의 arena_1216**에서 같은 스크립트가 돌아갑니다.
구조는 실물과 같습니다. 로봇마다 ROS 도메인을 따로 쓰고, 각 도메인에서 `waffle.launch.py`(팔·카메라 없는 시뮬 전용 Waffle Pi)가 `/odom`·`/tf`·`/cmd_vel`을 만들며,
그 위에서 Nav2 한 세트와 RMF(도메인 31)가 실행됩니다.

| 항목 | 시뮬레이션 값 |
|---|---|
| 로봇 | 기본 waffle1~3 (과제 PDF가 3대). `ROBOTS="waffle1 waffle2 waffle3 waffle4"`로 4대 |
| 도메인 | waffle*N* = **70+N** (71, 72, 73, 74). 실물 59~62와 겹치지 않음. 이 PC 안에서만 통신 (`LOCALHOST`) |
| 지도 | `maps/arena_1216_final.yaml` → 벽 19개 (`sim/arena_scene.py`가 지도 픽셀에서 충돌체 생성). 보이는 벽판·3030 기둥·카펫·조명은 `sim/assets/` |
| 로봇 모델 | `turtlebot3_manipulation_description/urdf/waffle_pi.urdf.xacro` → `sim/assets/waffle_pi.usdc` (실물 모델과 별도) |
| 시간 | 시뮬레이션 시간 (`/clock`, `use_sim_time:=true`) |
| 배터리 | **모의 값** `/battery_state` (`sensor_msgs/BatteryState`). 주행 중 0.3 %/s, 정지 0.03 %/s 감소, 자기 homeN 충전 위치(0.25 m 안)에 멈춰 있으면 2 %/s 충전 |

Isaac·브링업·Nav2는 모두 PC 이미지 하나(`waffle-pc:lyrical` = Isaac Sim 6.2 + Isaac Lab + Lyrical 전체 + 이 저장소 로봇 패키지)에서 돕니다. 없으면 첫 실행 때 `sim/Dockerfile.pc`로 자동으로 만들어집니다 (`isaac-lab-base` 이미지가 필요).

실행 (`waffle-mpx-lyrical/` 폴더에서. Isaac 창을 보려면 `ISAAC_GUI=1`, RViz를 끄려면 `NO_RVIZ=1`):

```bash
ISAAC_GUI=1 NO_RVIZ=1 SIM=1 bash "Script Bash/real_rmf.bash" config/arena.yaml
```

- 질문 두 번에 Enter. 처음 한 번은 셰이더 캐시를 만드느라 2~3분 걸리고 "응답 없음" 창이 뜰 수 있습니다 → **기다리기**. 캐시는 Docker 볼륨(`isaac-*-cache`)에 남아 다음부터 약 30초.
- `관제가 멈췄습니다 ... [Enter = 다시 시작]`이 나오면 Enter (RMF 연결이 첫 시도에 걸릴 때가 있음).
- `ISAAC_RECORD=<폴더>`: 위에서 본 화면을 프레임으로 저장 (영상용).

READY가 나오면 다른 터미널에서 실물과 같은 명령으로 작업을 보냅니다 (`SIM=1`을 꼭 붙입니다):

```bash
SIM=1 bash "Script Bash/real_task.bash" rotate cw --graph config/arena.yaml
```

READY 전에 보낸 명령은 거부되니 READY를 확인하고 보냅니다.

배터리 잔량 강제 입력 (예: waffle2를 15 %로, 이탈·충전 시험용):

```bash
ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic pub -1 /battery_set std_msgs/msg/Float32 '{data: 15.0}'
```

```bash
ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic echo /battery_state --field percentage
```

참고:
- Isaac 로그는 `docker logs isaac_arena`, 시뮬레이션 브링업 로그는 `lessons/19-open-rmf/runs/bringup_<이름>.log`에 남습니다.
- 시뮬레이션 라이다는 로봇 자기 몸을 처음부터 빼고 계산합니다. `scan_filter.py`는 실물과 똑같이 거치지만 지우는 점은 없습니다.
