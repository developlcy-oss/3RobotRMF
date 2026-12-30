# 실물 Waffle 4대 군집 주행 — 처음부터 같은 환경 만들기

19강 Open-RMF로 arena_1216 경기장에서 Waffle 4대를 동시에 주행시킨 구성(2026-12-18 실물 성공)을
다른 팀이 **그대로 재현**하기 위한 순서입니다. 각 단계마다

- **사람이 할 일**: 직접 손으로 해야 하는 것 (비밀번호 입력, 전원, 배치 등)
- **AI에게 줄 지시문**: Claude Code 같은 AI에게 그대로 붙여 넣을 문장
- **확인 기준**: 다음 단계로 넘어가도 되는지 판단하는 출력

을 적었습니다. 순서를 건너뛰지 마세요. 앞 단계가 안 되면 뒤 단계는 반드시 실패합니다.

> 실행 방법만 필요하면 [README.md](README.md)를 보세요. 이 문서는 "환경 설정" 중심입니다.

---

## 0. 먼저 알아 둘 구조

```
 관제 PC (Ubuntu 24.04, 한 대)                     로봇 Pi 4대 (각자 ROS_DOMAIN_ID)
 ┌──────────────────────────────────────┐          ┌──────────────────────────┐
 │ RMF 관제 (도메인 31, 이 PC 안에서만)    │          │ waffle1 Pi  도메인 59     │
 │ fleet.py ── 로봇마다 Nav2 (59~62)      │◀─Wi-Fi──▶│ waffle2 Pi  도메인 60     │
 │ Nav2: Docker 또는 이 PC에 설치한 Nav2   │          │ waffle3 Pi  도메인 61     │
 │ RViz + 중계 (4대를 한 화면에)           │          │ waffle4 Pi  도메인 62     │
 └──────────────────────────────────────┘          └──────────────────────────┘
        ▲ SSH로 각 Pi의 브링업을 켜고 끔 (비밀번호 없는 키 접속)
```

| 위치 | 하는 일 | 코드 수정 |
|---|---|---|
| **Pi** | 로봇 브링업만 (OpenCR·바퀴·팔·라이다) | **없음**. 각 Pi에 이미 빌드된 저장소를 그대로 씀 |
| **관제 PC** | RMF 관제, 로봇별 Nav2, RViz, 작업 지시 | **있음**. 아래 1단계 파일을 반드시 받아야 함 |

- **관제 도메인 31은 팀이 같이 써도 됩니다.** 관제 PC는 "이 PC 안 + 표에 적은 Pi"하고만 통신하도록 막혀 있어서
  (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` + `ROS_STATIC_PEERS=Pi 주소들`) 다른 사람 관제와 섞이지 않습니다.
- **로봇 도메인(59~62)은 로봇마다 달라야 합니다.** 같은 네트워크의 다른 팀과도 겹치면 안 됩니다.

---

## 1. 관제 PC에 우리 파일 받기 (필수)

**사람이 할 일**: 공유받은 압축 `waffle-mpx-lyrical-rmf.tar.gz`를 관제 PC에 복사합니다.
19강 폴더만 따로 받으면 안 됩니다. 스크립트가 저장소 안의 `turtlebot3_manipulation_bringup/config/nav2.yaml`과
지도를 같이 씁니다.

```bash
cd ~ && tar -xzf waffle-mpx-lyrical-rmf.tar.gz && cd waffle-mpx-lyrical && ls "Script Bash" lessons/19-open-rmf/maps
```

관제 PC 쪽에서 원본 저장소와 달라진 파일 (참고용):

| 파일 | 내용 |
|---|---|
| `Script Bash/` 전체 | 실행·점검·작업 스크립트, 이 문서 |
| `lessons/19-open-rmf/maps/`, `config/arena.yaml`, `lab_arena.yaml` | arena_1216 지도, 경로 그래프(방 4개 + 통로 4개, 통로마다 mutex N/E/S/W) |
| `fleet.py` | `--names`(waffle2만 쓰기 등), arena 그래프 허용 |
| `task.py` | `rotate cw/ccw` (방 단위 회전) |
| `record.py` | 통로 N/E/S/W 점유 표시 |
| `scan_filter.py` | 라이다에 찍히는 로봇 자기 몸(12 cm 이내) 제거 → Nav2는 `/scan_filtered` 사용 |
| `initial_pose.py` | 출발 위치를 AMCL에 자동 입력 |
| `fleet_view.py`, `config/fleet_view.rviz` | 4대를 RViz 한 화면에 |

**AI에게 줄 지시문**

```text
~/waffle-mpx-lyrical 이 19강 실물 군집 주행용 저장소야. "Script Bash/SETUP_GUIDE.md" 를 끝까지 읽고,
지금부터 이 문서의 단계 순서대로 나를 도와줘. 규칙:
- 코드는 고치지 말고 환경 설정만 해. 고쳐야 할 것 같으면 먼저 이유를 말하고 물어봐.
- 비밀번호는 절대 대신 입력하지 말고, 내가 직접 칠 명령만 알려 줘.
- sudo 가 필요한 명령은 실행하지 말고 나한테 명령을 줘.
- 로봇이 움직이는 명령(real_rmf.bash 주행 허용, real_task.bash)은 내가 직접 해.
- 내가 실행 중인 bash 스크립트 파일은 그 실행이 끝날 때까지 수정하지 마.
1단계: 압축이 제대로 풀렸는지 확인해 줘 (Script Bash, lessons/19-open-rmf/maps, turtlebot3_manipulation_bringup/config/nav2.yaml).
```

**확인 기준**: 세 경로가 모두 있으면 통과.

---

## 2. 관제 PC: ROS 2 Lyrical + Open-RMF + Nav2

관제 PC는 **Ubuntu 24.04 amd64** 기준입니다 (26.04는 [19강 INSTALL.md](../lessons/19-open-rmf/INSTALL.md) 2절 참고).

### 2-1. ROS 저장소 등록 (24.04)

Lyrical 바이너리는 NVIDIA Isaac ROS 빌드팜에서 받습니다. **24.04에 26.04용 저장소를 등록하지 마세요.**

```bash
sudo apt update && sudo apt install -y ca-certificates curl gnupg software-properties-common && sudo add-apt-repository -y universe && cd /tmp && curl -fLO https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.noble_all.deb && sudo dpkg -i ros2-apt-source_1.3.0.noble_all.deb
```

```bash
base=https://isaac.download.nvidia.com/isaac-ros && key=/usr/share/keyrings/nvidia-isaac-ros.gpg && curl -fsSL "$base/repos.key" | gpg --dearmor | sudo tee $key > /dev/null && echo "deb [signed-by=$key] $base/release-5.0 noble main" | sudo tee /etc/apt/sources.list.d/nvidia-isaac-ros.list && echo "deb [arch=amd64 signed-by=$key] $base/ubuntu/main noble main" | sudo tee /etc/apt/sources.list.d/nvidia-isaac-ros-buildfarm.list && sudo apt update && apt-cache policy ros-lyrical-ros-base ros-lyrical-rmf-fleet-adapter-python
```

**확인 기준**: `apt-cache policy` 결과에 `후보(Candidate): (none)`이 아니라 버전 번호가 보여야 합니다.

### 2-2. 패키지 설치 (한 번에)

```bash
sudo apt install -y ros-lyrical-ros-base ros-lyrical-rmw-fastrtps-cpp ros-lyrical-ros2launch ros-lyrical-rmf-traffic-ros2 ros-lyrical-rmf-task-ros2 ros-lyrical-rmf-fleet-adapter ros-lyrical-rmf-fleet-adapter-python ros-lyrical-rmf-fleet-msgs ros-lyrical-rmf-task-msgs ros-lyrical-rmf-traffic-msgs ros-lyrical-rmf-building-map-msgs ros-lyrical-nav2-msgs ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-tf2-ros-py ros-lyrical-tf2-ros ros-lyrical-rviz2 python3-numpy python3-yaml python3-pil python3-tk fonts-dejavu-core fonts-noto-cjk
```

- **Nav2를 Docker로 돌리는 PC**(`waffle-pc:lyrical` 이미지가 있는 PC)는 Nav2 본체가 없어도 되지만,
  **`ros-lyrical-nav2-msgs`는 반드시 필요**합니다 (관제가 Nav2에 목표를 보낼 때 씀).
- Docker가 없으면 스크립트가 자동으로 이 PC의 Nav2를 씁니다. 따로 설정할 것은 없습니다.

### 2-3. 터미널 환경 충돌 정리 (자주 막히는 곳)

`~/.bashrc`에서 **다른 ROS 환경을 자동으로 불러오면** 스크립트의 `env.bash`가 거부하거나 RMF를 못 찾습니다.

```bash
grep -n "source .*setup.bash\|ROS_DOMAIN_ID\|ROS_AUTOMATIC_DISCOVERY_RANGE\|ROS_LOCALHOST_ONLY" ~/.bashrc
```

- `/opt/ros/humble`, `jazzy` 등 **다른 배포판을 source하는 줄**이 있으면 주석 처리합니다.
- 소스 빌드 Lyrical(`~/ros2_lyrical`)을 source하는 줄은 둬도 됩니다. 스크립트가 `/opt/ros/lyrical`을 먼저 불러옵니다.
  (그 PC의 `/opt/ros/lyrical`에 rviz2가 없으면 `~/ros2_lyrical`의 rviz2를 자동으로 씁니다.)
- `ROS_DOMAIN_ID` 등을 export하는 줄은 둬도 됩니다. 스크립트가 덮어씁니다.

**AI에게 줄 지시문**

```text
2단계: 관제 PC 환경을 점검해 줘. 다음을 확인하고 결과를 표로 보여 줘. sudo 는 실행하지 말고 필요한 명령만 줘.
1) OS 버전과 아키텍처 (lsb_release, dpkg --print-architecture)
2) /opt/ros/lyrical 존재 여부, apt-cache policy ros-lyrical-ros-base ros-lyrical-rmf-fleet-adapter-python ros-lyrical-nav2-msgs
3) python3 로 rmf_adapter, nav2_msgs.action, rmf_building_map_msgs import 가능 여부 (/opt/ros/lyrical/setup.bash source 후)
4) ~/.bashrc 에서 다른 ROS 배포판을 source 하는 줄
5) docker 와 waffle-pc:lyrical 이미지 유무 (docker image inspect waffle-pc:lyrical)
빠진 것이 있으면 SETUP_GUIDE.md 2-1, 2-2 의 명령 중 필요한 것만 골라서 알려 줘.
```

**확인 기준**: 아래가 `ok`를 출력하면 통과.

```bash
source /opt/ros/lyrical/setup.bash && python3 -c "import rmf_adapter, nav2_msgs.action, rmf_building_map_msgs; print('ok')"
```

---

## 3. 로봇 Pi 준비 (코드 수정 없음)

각 Pi는 **평소 브링업이 되는 상태**면 됩니다. 스크립트가 SSH로 들어가 아래 두 위치 중 빌드된 곳을 자동으로 찾습니다.

| 저장소 위치 | 빌드(install) 위치 |
|---|---|
| `~/git/waffle-mpx-lyrical` | 같은 폴더 또는 상위 폴더 |
| `~/waffle_mpx/src` | `~/waffle_mpx` |

- **다른 위치에 있으면 자동 감지가 실패합니다.** 위 둘 중 하나로 옮기거나 링크를 만드세요.
- Pi `~/.bashrc`의 `ROS_DOMAIN_ID`, `WAFFLE_MPX_WS`, 다른 프로젝트 함수(`robenv`, `bringup` 등)는 그대로 둬도 됩니다.
  스크립트가 도메인과 빌드 위치를 직접 지정합니다. **단, Pi에서 손으로 켤 때 다른 프로젝트의 `bringup` 단축 명령을 쓰면
  다른 로봇 설정으로 켜지니 쓰지 마세요.**
- 시리얼 권한: Pi 사용자가 `dialout` 그룹이어야 합니다 (`groups`로 확인, 없으면 `sudo usermod -aG dialout $USER` 후 재로그인).
- 장치: OpenCR `/dev/ttyACM0`, 라이다 `/dev/ttyUSB0`.
- 시계: NTP 동기화(`timedatectl`의 `System clock synchronized: yes`). 시간대가 UTC여도 괜찮습니다 (실제 시각만 맞으면 됨).
- **라이다 방향**: 4대 모두 라이다 0°가 차체 정면(팔·카메라 쪽)이어야 합니다. 소프트웨어 보정은 쓰지 않습니다.

**AI에게 줄 지시문** (4단계의 SSH 키 등록이 끝난 뒤)

```text
3단계: Script Bash/rmf_real_env.bash 의 ROBOT_TABLE 에 적힌 각 Pi에 SSH(BatchMode)로 들어가서, 로봇을 켜지 말고
읽기만 해서 확인해 줘: 저장소와 빌드 위치(SETUP_GUIDE.md 3단계 표의 두 위치), install/turtlebot3_manipulation_bringup 유무,
/dev/ttyACM0 와 /dev/ttyUSB0, dialout 그룹, timedatectl 동기화, 지금 실행 중인 브링업 프로세스.
로봇별로 표로 정리하고, 위치가 표와 다르면 어떻게 맞출지 제안해 줘.
```

**확인 기준**: 5단계의 `real_check.bash`에서 로봇마다 `Pi 빌드`, `Pi 장치`가 `[확인]`.

---

## 4. 네트워크와 SSH 키 (사람이 직접)

### 4-1. 같은 Wi-Fi
관제 PC와 4대 Pi가 **같은 Wi-Fi(같은 대역)**에 있어야 하고, 이름(`pa22.local` 등)으로 찾을 수 있어야 합니다.

```bash
for h in pa22 pa3rpi pa05 papimon; do printf "%-8s " $h; getent ahostsv4 $h.local | awk 'NR==1{print $1}' || echo "찾지 못함"; done
```

Pi가 다른 Wi-Fi에 붙었으면 그 Pi에서 (모니터·키보드 연결을 권장, SSH는 끊김):

```bash
sudo nmcli connection modify "올바른_와이파이" connection.autoconnect yes connection.autoconnect-priority 100 && sudo nmcli connection modify "잘못_잡힌_와이파이" connection.autoconnect no && sudo reboot
```

### 4-2. SSH 키 등록 (로봇마다 한 번, **관제 PC 터미널**에서)

```bash
ssh-copy-id <사용자>@<Pi이름>.local
```

비밀번호는 **사람이 직접** 입력합니다. AI에게 비밀번호를 알려 주거나 대신 입력시키지 마세요.
확인 (비밀번호를 묻지 않고 Pi 이름이 나오면 성공):

```bash
ssh -o BatchMode=yes <사용자>@<Pi이름>.local hostname
```

---

## 5. 내 팀 로봇에 맞게 설정 (파일 한 곳)

`Script Bash/rmf_real_env.bash`의 **`ROBOT_TABLE`** 네 줄만 고치면 모든 스크립트가 따라갑니다.

```bash
ROBOT_TABLE='
waffle1 59 pa22@pa22.local auto
waffle2 60 pa3rpi.local    auto
waffle3 61 pa05@pa05.local auto
waffle4 62 june@papimon.local auto
'
```

| 칸 | 뜻 | 규칙 |
|---|---|---|
| 1 | 로봇 이름 | `waffle1`~`waffle4`. **waffleN은 homeN 방에서 출발** |
| 2 | Pi의 ROS_DOMAIN_ID | 로봇마다 다르게, 다른 팀과도 겹치지 않게. 관제 도메인(31)과도 달라야 함 |
| 3 | Pi SSH 주소 | `사용자@이름.local` (사용자가 PC와 같으면 이름만) |
| 4 | 브링업 방식 | `auto` = 스크립트가 SSH로 켬 (키 등록 필요), `manual` = 실행 중 화면에 나오는 명령을 Pi에서 직접 실행 |

- 관제 도메인이 31이 아니면 실행할 때 `ROS_DOMAIN_ID_RMF=번호`를 앞에 붙입니다.
- 일부 로봇만 쓸 때는 표를 고치지 말고 실행할 때 `ROBOTS="waffle1 waffle3"`처럼 고릅니다.
- 경로 그래프 복사본(한 번만): `cd lessons/19-open-rmf && cp config/arena.yaml lab_arena.yaml`

**AI에게 줄 지시문**

```text
5단계: 우리 팀 로봇 정보는 다음과 같아. Script Bash/rmf_real_env.bash 의 ROBOT_TABLE 만 이 값으로 바꿔 줘.
(다른 줄은 건드리지 마.)
- waffle1: Pi ROS_DOMAIN_ID=__, SSH __@__.local
- waffle2: Pi ROS_DOMAIN_ID=__, SSH __@__.local
- waffle3: Pi ROS_DOMAIN_ID=__, SSH __@__.local
- waffle4: Pi ROS_DOMAIN_ID=__, SSH __@__.local
브링업 방식은 SSH 키 접속이 되는 로봇만 auto, 나머지는 manual 로 해 줘. 바꾼 뒤 각 Pi 이름이 IP로 조회되는지와
lessons/19-open-rmf/lab_arena.yaml 이 있는지 확인해 줘 (없으면 config/arena.yaml 을 복사).
```

### 5-1. 전체 점검 (아무것도 바꾸지 않음, 로봇 안 움직임)

```bash
bash ~/waffle-mpx-lyrical/"Script Bash"/real_check.bash
```

**확인 기준**: 마지막 줄 `모두 준비됐습니다`. `[필요]`가 나오면 그 아래 화살표의 해결 방법을 따릅니다.

---

## 6. 경기장 배치

![출발 위치](../lessons/19-open-rmf/maps/start_positions.png)

| 로봇 | 방 (지도 원점 = 경기장 왼쪽 아래 구석) | 로봇 중심에서 벽 안쪽 면까지 |
|---|---|---|
| waffle1 | 왼쪽 위 | 왼쪽 벽 0.36 m, 위쪽 벽 0.36 m |
| waffle2 | 오른쪽 위 | 오른쪽 벽 0.31 m, 위쪽 벽 0.31 m |
| waffle3 | 오른쪽 아래 | 오른쪽 벽 0.34 m, 아래쪽 벽 0.36 m |
| waffle4 | 왼쪽 아래 | 왼쪽 벽 0.34 m, 아래쪽 벽 0.34 m |

- **네 대 모두 정면(팔·카메라)이 오른쪽 벽**(4.50 m 긴 벽과 나란한 방향)을 보게 둡니다. 그림의 노란 띠가 정면입니다.
- 거리는 로봇 중심(좌우 바퀴 축의 가운데)에서 잽니다. 출발 위치는 고정이며 배터리도 이 자리에서 교체합니다.
- 지도에서 읽은 좌표로, 실측과 Nav2 확인 전입니다. 벽과 가까우니 처음에는 한 대로 확인합니다.
- 경기장 위아래 구분: 위·아래 벽에는 42 cm 짧은 벽이 2개씩, 왼쪽·오른쪽 벽에는 76 cm 칸막이가 1개씩.
- **켜기 전에 팔을 접힌 기본 자세로** 손으로 맞춥니다 (관절이 범위를 벗어난 채 켜지면 모터 오류가 나기 쉬움).
- 배터리를 충전된 것으로 씁니다.

---

## 7. 실행 (사람이 직접)

**터미널 1**

```bash
bash ~/waffle-mpx-lyrical/"Script Bash"/real_rmf.bash
```

1. `Enter` → 4대 브링업(SSH) → **Nav2를 한 대씩** 띄우며
   `waffleN: Nav2 시작 (시도 1) 위치 추정 .. 준비됨, 출발 위치 보냄, 경로 계획 . 준비됨` 이 차례로 나옵니다.
2. RViz가 뜨고 지도와 4대의 스캔이 보입니다. **스캔 점이 벽선과 겹치면** 정상입니다.
   어긋난 로봇만 RViz 툴바 **2D Pose Estimate**(왼쪽부터 waffle1~4)로 고칩니다:
   버튼을 누르고 → 로봇 자리를 클릭한 채 → **오른쪽으로 드래그** (빨간 축 = 로봇 정면). 로봇마다 버튼을 다시 누릅니다.
3. `위치 확인 통과` → `Enter` → **`READY nav2 waffle1 waffle2 waffle3 waffle4`**

**터미널 2** (READY 뒤)

```bash
bash ~/waffle-mpx-lyrical/"Script Bash"/real_task.bash rotate cw
```

| 명령 | 동작 |
|---|---|
| `rotate cw` / `rotate ccw` | 각 로봇이 지금 방에서 시계/반시계 한 칸 |
| `rotate cw --steps 2` | 두 칸 (대각선 방) |
| `patrol goal2 --robot waffle2` | 한 로봇만 특정 지점으로 |
| `cancel <작업ID>` | 작업 취소 (ID는 터미널 1의 `TASK` 줄) |

터미널 1에 `MUTEX N waffle1 통과 중` / `MUTEX N 비어 있음`처럼 통로 점유가 표시됩니다.

**종료**: 터미널 1에서 `Ctrl+C` **한 번** → `관제가 멈췄습니다` 에서 `q` → `Nav2와 로봇 브링업 종료`까지 기다림
(10초 안팎). RViz는 직접 닫습니다. `Ctrl+C`를 여러 번 누르면 정리가 끊겨 Pi에 브링업이 남을 수 있습니다
(다음 실행 때 자동 정리됨).

**AI에게 줄 지시문** (실행 중 문제가 생겼을 때)

```text
real_rmf.bash 실행 중에 아래 출력이 나왔어. 로봇은 켜 둔 채로 원인을 진단해 줘.
읽기만 해서 확인하고(docker logs nav2_<이름>, lessons/19-open-rmf/runs/bringup_<이름>.log,
로봇 도메인별 /tf·/scan·Nav2 lifecycle 상태), SETUP_GUIDE.md 8단계 표와 비교해서 원인과 해결 방법을 알려 줘.
실행 중인 real_rmf.bash 파일은 수정하지 마.
<여기에 터미널 출력 붙여 넣기>
```

---

## 8. 문제 해결 (실제로 겪은 것)

| 증상 (터미널 1 또는 RViz) | 원인 | 해결 |
|---|---|---|
| `IP를 찾지 못했습니다` | Pi 꺼짐 / 다른 Wi-Fi | 4-1. 지금 안 쓰면 `ROBOTS=`에서 빼기 |
| `비밀번호 없이 SSH 접속이 안 됩니다` | 키 미등록 | 4-2 `ssh-copy-id` |
| `"map" passed to lookupTransform … does not exist` (시작 직후) | 출발 위치를 아직 안 받음 | 기다리거나, 확인 단계에서 `p`(출발 위치 다시 보내기) |
| `home_error` 0.35 m 초과 | 로봇이 출발 방에 없음 / RViz 방향 잘못 찍음 | 로봇을 6단계 자리로, 오른쪽을 보게 놓고 `p` |
| RViz 스캔이 벽과 비스듬히 어긋남 | 2D Pose Estimate 드래그 방향이 틀림 | 빨간 축이 오른쪽을 보게 다시 찍기 |
| `Nav2 시작 (시도 2) … 안 켜짐` 반복 | PC 부하로 Nav2 기동 실패 | `q`로 끄고 재실행. 반복되면 `ROBOTS=`로 대수를 줄여 확인 |
| `Nav2 goal rejected` → 4대 모두 정지 | 그 로봇의 Nav2 경로 계획이 안 켜짐 | `q` 후 재실행 (스크립트가 경로 계획까지 확인함) |
| `TF age 2.0s` / 한 로봇만 안 움직임 | **로봇 하드웨어**: 브링업 로그에 `There is no status packet`, `Can't control wheels`, `Deactivating … hardware` | 배터리 교체, **OpenCR 전원을 껐다 켜기**(다이나믹셀 오류는 전원을 꺼야 풀림), 팔을 기본 자세로 |
| 목표는 받았는데 제자리, Nav2 로그 `Failed to make progress` | 라이다가 로봇 몸을 장애물로 봄 | `scan_filter.py`가 처리. 라이다 정면 방향과 장착 상태 확인 |
| 한 로봇의 스캔이 두 겹, 바퀴 안 움직임 | 이전 실행의 브링업이 Pi에 남음 | 재실행하면 자동 정리. 수동: Pi에서 `pkill -f robot.launch.py` |
| `READY`가 안 나오고 멈춤 | RMF 내부 통신 연결 실패 (일시적) | 60초 뒤 자동으로 끊고 다시 시작을 물음 → `Enter` |
| 종료가 오래 걸림 | 정리 중 | `Nav2와 로봇 브링업 종료`까지 기다림 |
| (Docker PC) 지도가 RViz에 안 보임 | Docker 공유 메모리 통신 | 스크립트가 UDP로 고정해 처리됨. 직접 docker run 하지 말 것 |

로그 위치: Pi 브링업 `lessons/19-open-rmf/runs/bringup_<이름>.log`, Nav2 `docker logs nav2_<이름>`
(Docker 없는 PC는 `runs/nav2_<이름>.log`), 관제 코어 `runs/core.log`, RViz 중계 `runs/real_view.log`.

---

## 9. AI에게 줄 전체 지시문 (한 번에)

처음 세팅할 때 아래를 그대로 붙여 넣으면 AI가 이 문서 순서대로 진행합니다.

```text
~/waffle-mpx-lyrical 는 19강 Open-RMF 실물 Waffle 4대 군집 주행 구성이야.
"Script Bash/SETUP_GUIDE.md" 를 끝까지 읽고 1단계부터 8단계까지 순서대로 우리 환경을 같은 구성으로 맞춰 줘.

지켜야 할 규칙:
1. 코드(.py, .bash)는 고치지 마. 환경 설정과 rmf_real_env.bash 의 ROBOT_TABLE 만 바꿔. 다른 수정이 필요하면 먼저 이유를 말하고 물어봐.
2. 비밀번호는 절대 대신 입력하지 마. ssh-copy-id 처럼 비밀번호가 필요한 명령은 내가 직접 칠 수 있게 명령만 줘.
3. sudo 명령은 실행하지 말고 나에게 명령을 줘.
4. 로봇이 움직이는 단계(real_rmf.bash 의 주행 허용, real_task.bash)는 내가 직접 해. 너는 읽기 전용 확인만 해.
5. Pi 에서는 읽기만 해 (파일 수정 금지). 로봇 브링업은 real_rmf.bash 로만 켜.
6. 내가 실행 중인 bash 스크립트 파일은 그 실행이 끝날 때까지 수정하지 마.
7. 각 단계가 끝나면 "확인 기준" 을 실제로 확인한 결과를 보여 주고, 통과했을 때만 다음 단계로 가.

우리 팀 정보:
- 관제 도메인: 31 (팀 공용)
- waffle1: Pi ROS_DOMAIN_ID=__, SSH __@__.local
- waffle2: Pi ROS_DOMAIN_ID=__, SSH __@__.local
- waffle3: Pi ROS_DOMAIN_ID=__, SSH __@__.local
- waffle4: Pi ROS_DOMAIN_ID=__, SSH __@__.local
```

---

## 부록: 확인된 사실과 한계

- 2026-12-18 실물 4대(pa22·pa3rpi·pa05·papimon), Docker Nav2 PC에서 `rotate cw` 주행 성공.
- **Docker 없는 PC(이 PC에 설치한 Nav2)로는 아직 실물 주행을 돌려 보지 않았습니다.** 처음엔 1~2대로 시험하세요.
- 경로 그래프(`lab_arena.yaml`) 좌표는 지도에서 읽은 값입니다. 통로 통과를 더 안정적으로 하려면 RViz **Publish Point**로
  실측해서 고치세요 (`cd lessons/19-open-rmf && source ../../"Script Bash"/rmf_real_env.bash && ros2 topic echo /clicked_point`).
- 4대가 동시에 Nav2를 쓰면 관제 PC 부하가 큽니다. 한 대씩 기동하도록 되어 있어 시작에 1~2분 걸립니다.
