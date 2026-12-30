# 편대 관제 모니터 및 Pi 상태 발행 노드

## 팀 레포 기준 실행 순서

1. 관제 PC에서 팀의 `real_rmf.bash`로 브링업과 Nav2를 실행한다(팀 실행 절차 따름).
2. 각 Pi에 이 폴더를 복사한다.
   ```bash
   rsync -a lessons/23-formation/ pa22@pa22.local:~/23-formation/      # waffle1
   rsync -a lessons/23-formation/ pa3rpi.local:~/23-formation/         # waffle2
   rsync -a lessons/23-formation/ pa05@pa05.local:~/23-formation/      # waffle3
   rsync -a lessons/23-formation/ june@papimon.local:~/23-formation/   # waffle4
   ```
3. 각 Pi에서 상태 노드를 실행한다(브링업/Nav2가 이미 떠 있는 터미널 환경과 별개로 실행).
   ```bash
   bash ~/23-formation/pi.bash waffle1   # 기체마다 waffle1~4
   ```
   Pi에서 `getent ahostsv4 pa3rpi.local`처럼 다른 Pi의 이름이 IP로 바뀌어야 한다. 안 되면
   `FORMATION_PEERS="<IP>;<IP>;<IP>"`를 앞에 붙여 직접 지정한다.
4. 관제 PC에서 모니터를 실행한다.
   ```bash
   bash run.bash live
   ```

`run.bash live`는 `../../Script Bash/rmf_real_env.bash`를 source해 `NAMES`, `DOMAINS`, 관제 PC용 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`/`ROS_STATIC_PEERS`를 사용하고, `monitor.py --names $NAMES --domains $DOMAINS`를 실행한다.

## 3대만 사용할 때

PC와 모든 Pi에서 똑같이 `ROBOTS`를 앞에 붙인다. 명단이 다르면 순번이 정해지지 않는다.

```bash
ROBOTS="waffle1 waffle2 waffle3" bash run.bash live
ROBOTS="waffle1 waffle2 waffle3" bash ~/23-formation/pi.bash waffle1
```

`state_node.py`/`monitor.py`는 `--names`가 없으면 `ROBOTS` 환경변수, 그것도 없으면 `config/formation.yaml`의 `robots` 전체를 사용한다. `ROBOTS`의 나열 순서가 초기 순번이다.

## 도메인/통신

| 이름 | ROS_DOMAIN_ID | 호스트 |
| --- | ---: | --- |
| waffle1 | 59 | pa22.local |
| waffle2 | 60 | pa3rpi.local |
| waffle3 | 61 | pa05.local |
| waffle4 | 62 | papimon.local |
| 관제 PC(RMF) | 31 | (관제 PC) |
| 편대 공유(피어) | 90 | (Pi 간 /formation/peers) |

- 로봇/관제 도메인(59~62, 31)과 공유 도메인(90)은 분리한다.
- `state_node.py`는 자기 도메인 Context와 공유 도메인 Context를 분리해 만든다. 공유 도메인 초기화 동안에만 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_STATIC_PEERS=<FORMATION_PEERS>`를 적용하고, 초기화 후 원래 환경을 복원한다.
- 자기 도메인 Context는 현재 환경(브링업/관제 PC Nav2 통신 설정)을 그대로 사용한다.
- Pi끼리는 주소를 직접 지정하므로 Wi-Fi의 클라이언트 간 통신 차단(AP isolation)이 꺼져 있어야 한다.
- `pi.bash`는 `FORMATION_PEERS`가 비어 있으면 설정의 host를 `getent ahostsv4`로 조회해 `;`로 연결해 export한다. 조회 실패/루프백 주소는 경고 후 제외한다.

## 과제 조건과 팀 구성 차이

과제는 Nav2를 각 Pi에서 실행하라고 하지만, 현재 팀의 `real_rmf.bash`는 관제 PC에서 실행한다. 이 노드는 자기 도메인의 `map -> base_link` TF를 읽으므로 어느 쪽에서 실행해도 동작하도록 만들었다(실물 미검증).

## 모니터 실행

```bash
bash run.bash demo                    # 모의 로봇 4대 + 모니터
bash run.bash demo --robots 3         # 모의 로봇 3대 + 모니터
bash run.bash demo --leaver 1          # 선두(1호기) 이탈: 복귀 뒤 2,3,4,1
bash run.bash demo --speed 4 --fault wrong-order
bash run.bash demo --fault dropout
bash run.bash demo --fault low-battery   # 이탈하지 않는 로봇의 배터리가 내려가 경고가 뜬다
bash run.bash live                    # 실물 로봇 보기 전용
bash run.bash rmf                     # 모의 RMF로 웹 명령 시험(실물 없음)
bash run.bash live --control          # 실물 로봇에 웹 명령 사용. 로봇이 실제로 움직인다
NO_BROWSER=1 bash run.bash demo       # 브라우저를 열지 않음
```

모니터 주소: `http://127.0.0.1:3023` (루프백만 바인드). `rmf`와 `live --control`일 때만 명령을 보낸다.

- **지도:** `../19-open-rmf/lab_arena.yaml`과 `maps/arena_1216_final.yaml`에서 벽, 주행 경로, 출발·배터리 교체 위치를 읽는다. 로봇의 노란 띠가 정면이다. 지도 파일은 모니터를 시작할 때 한 번 읽는다.
- **배터리 경고:** 순번 판정과 따로 표시한다. 주황은 `leave_battery_pct` 이하인데 아직 편대에 있는 로봇, 빨강은 모터 전원 차단 전압(`motor_cutoff_v`, 약 27.8 %) 이하인 로봇이다. 배터리 교체 중인 로봇은 제외한다.
- **모의 로봇:** 실제 주행 경로를 돌고 자기 출발 위치에서 배터리를 교체한다. 벽과 다른 로봇을 피하는 Nav2 주행을 재현한 것은 아니다.

## 웹 명령

`live --control`은 팀의 `real_rmf.bash`로 Open-RMF가 이미 실행 중이어야 한다. **실물에서는 아직 시험하지 않았다.**

- **연결 확인:** 로봇마다 상태 수신, 배터리(이탈 기준 초과), 위치, Nav2, Open-RMF 등록을 확인한다. 참가 로봇이 모두 정상이어야 이동 명령을 보낼 수 있다. 출발 위치는 참고로만 표시한다. 자기 출발 위치에서 배터리를 교체 중인(`CHARGING`) 로봇은 제외한다.
- **이동:** Open-RMF task API로만 보낸다. 다른 로봇이 출발 위치 밖에 서 있으면 막는다. RMF가 서 있는 로봇을 피하지 않기 때문이다. 이때도 움직이는 로봇이 없으면 자기 출발 위치로 돌아가는 명령은 허용한다.
- **전체 정지:** 연결 상태와 관계없이 누를 수 있다. 진행 중인 RMF 작업을 모두 취소하고 새 이동을 잠근다. 작업이 없고 모든 로봇이 2초 동안 멈춘 것을 확인해야 해제할 수 있다. 10초 안에 확인되지 않으면 현장 비상정지를 안내한다.
- **비상정지가 아니다:** Wi-Fi나 관제 PC가 멈추면 전달되지 않는다. Pi가 스스로 멈추는 기능은 아직 없으므로 현장 비상정지 담당자가 필요하다.
- **편대 출발:** 간격 제어가 없어 사용할 수 없다.
- 명령은 이 PC의 브라우저에서만 받는다(루프백 주소, 같은 출처, 전용 헤더 확인).

## Pi 실행

```bash
bash ~/23-formation/pi.bash waffle2
bash ~/23-formation/pi.bash waffle2 --simulate-battery
```

- `pi.bash`는 `/opt/ros/lyrical/setup.bash`를 source하고, `ROS_LOCALHOST_ONLY`/`ROS_AUTOMATIC_DISCOVERY_RANGE`를 해제한 뒤 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DOMAIN_ID`(설정 기준), `WAFFLE_NAME`을 설정한다.
- 허용 로봇 이름은 `config/formation.yaml`의 `robots` 키뿐이다.
- `--simulate-battery`가 없으면 `battery_interface_broadcaster`가 active가 아닐 때 spawner를 실행한다. 실패해도 경고 후 계속하며 배터리는 측정값 없음이 된다.

## 토픽

| 토픽 | 타입 | 도메인 | 방향 / 주기 | 설명 |
| --- | --- | --- | --- | --- |
| `/formation/state` | `std_msgs/msg/String` (JSON) | 자기 로봇 도메인 | 발행 5 Hz | 상태 보고 9개 키 |
| `/formation/set_state` | `std_msgs/msg/String` | 자기 로봇 도메인 | 구독 | `LEAVING`, `CLEARED`, `CHARGING`, `RETURNING`, `FORMATION` |
| `/battery_interface_broadcaster/values` | `control_msgs/msg/Float64Values` | 자기 로봇 도메인 | 구독 (실측) | `values[0]` 전압(V), 최근 5초 평균 |
| `/formation/battery_sim` | `std_msgs/msg/Float32` | 자기 로봇 도메인 | 구독 (`--simulate-battery`) | 0~100 |
| `/formation/peers` | `std_msgs/msg/String` (JSON) | 공유 도메인(기본 90) | 발행+구독 5 Hz | 소속 기록 교환 |
| tf `map -> base_link` | tf2 | 자기 로봇 도메인 | 조회 | `x,y,yaw` 또는 셋 다 `null` |

## 데이터 규약

각 로봇이 자기 ROS 도메인에서 `/formation/state` (`std_msgs/String`, JSON) 를 5 Hz로 발행한다.

```json
{"robot":"waffle2","state":"FORMATION","order":2,"target":"waffle1","battery_pct":78.5,"battery_simulated":true,"x":0.0,"y":0.0,"yaw":0.0}
```

- `state`: `FORMATION | LEAVING | CHARGING | RETURNING`
- `order`: 편대 순번(1부터), 편대 밖이면 `0`, 순번 미정이면 `null`
- `target`: 바로 앞 로봇 이름, 선두/편대 밖은 `""`, 순번 미정이면 `null`
- `battery_pct`: `0~100` 또는 측정값 없음 `null`
- `x, y, yaw`: 셋 다 숫자이거나 셋 다 `null`

## 상태 명령 예시

```bash
ros2 topic pub --once -w 1 /formation/set_state std_msgs/msg/String "{data: LEAVING}"
```

허용 전이: `FORMATION -> LEAVING`, `LEAVING` 중 `CLEARED`, `LEAVING -> CHARGING`, `CHARGING -> RETURNING`, `RETURNING -> FORMATION`. `ready` 전에는 거부된다.

## 순번 결정 규칙

- 기준 순번은 참가 로봇 이름 순서(기본 `config/formation.yaml`의 `robots` 순서, 또는 `ROBOTS`).
- 각 로봇은 공유 도메인의 `/formation/peers`로 `{rev, state, cleared, seq}`를 교환한다. `rev`가 큰 기록을 채택한다.
- `FORMATION -> LEAVING`(또는 LEAVING 누락 후 CHARGING/RETURNING)이면 기준에서 제거된다. 이탈 로봇이 `CLEARED` 전이면 뒤 로봇은 기존 순번/추종 대상을 유지한다.
- 편대 밖 로봇이 `FORMATION`이 되면 최대 `seq + 1`로 후미에 붙는다.
- 중복 이름 노드가 감지되면 최근 2초 동안 `order,target`을 `null`로 발행한다.

## 한계

- 모니터의 순번은 로봇이 보고한 값 기준이다. 실제 위치로 순번을 재계산하지 않는다.
- 이탈/복귀 자동 명령과 간격 제어는 없다. 웹에도 배터리 교체 보내기와 복귀 버튼은 아직 없다.
- 3대/4대가 동시에 모두 재시작하면 초기 순번으로 돌아간다.
- 배터리 변환식(`battery_empty_v: 10.5`, `battery_full_v: 12.3`, `motor_cutoff_v: 11.0`)은 OpenCR `turtlebot3_ros2` 펌웨어 기준이다. 매니퓰레이터 펌웨어 동일성은 실물 미검증이다.
- 설정값(`config/formation.yaml`)은 임시값이다. `leave_battery_pct: 30`(11.04 V)은 맵이 작아 교체 위치까지 가깝다는 팀 판단으로 정했다. 모터 차단 전압 11.0 V와 0.04 V 차이이므로 주행 중 전압이 얼마나 떨어지는지 실물에서 확인해야 한다.

## 라이다와 장애물 표시

지도에 각 로봇의 라이다 점이 실시간으로 나옵니다. 지도 제목 줄의 **크게 보기**를 누르면 창 전체로 커지고, `Esc`로 닫습니다.

| 표시 | 뜻 |
|---|---|
| 하늘색 점 | 지도에 있는 벽(0.15 m 이내) |
| 회색 점 | 다른 로봇(보고된 중심에서 0.35 m 이내) |
| 주황 점, 빨간 원 | 지도에 없는 물체. 거리는 로봇 중심 기준 |

- Pi의 `state_node.py`가 `/scan`을 지도 좌표로 바꿔 로봇 도메인의 `/formation/scan`(String JSON, 최대 180점)으로 보냅니다. `map` 위치 추정이 있어야 나옵니다. Pi에도 새 버전의 폴더가 필요합니다.
- **표시만 합니다.** 이 화면은 장애물 때문에 로봇을 멈추지 않습니다. 회피와 정지는 Nav2가 맡습니다.
- 벽에서 0.15 m 안쪽에 붙은 물체는 벽으로 보이고, 라이다 높이보다 낮은 물체는 잡히지 않습니다.
- 위치 추정이 틀리면 벽이 장애물로 보일 수 있습니다. 많이 어긋나면 경고가 나옵니다.
- `demo`와 `rmf`의 점과 움직이는 장애물은 모의 값(`mock_scan.py`)입니다. 모의 로봇은 이 장애물을 피하지 않습니다.
