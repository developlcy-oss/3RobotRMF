#!/usr/bin/env bash
# Check this PC and the robots' Pis before real_rmf.bash; prints what is missing and how to fix it.
# Changes nothing and moves no robot. Checks the robots in ROBOTS (rmf_real_env.bash).
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
missing=0
ok() { echo "[확인] $1"; }
need() { echo "[필요] $1"; echo "       → $2"; missing=1; }

if [[ ! -f /opt/ros/lyrical/setup.bash ]]; then
  need 'ROS 2 Lyrical (/opt/ros/lyrical)' 'lessons/19-open-rmf/INSTALL.md 2절'
  exit 1
fi
if ! source "$here/rmf_real_env.bash"; then
  need 'Pi 주소 확인' '위 로봇의 Pi 전원과 Wi-Fi를 확인하거나, 지금 쓰지 않으면 ROBOTS="..." 에서 빼세요'
  exit 1
fi
ok "관제 도메인 $ROS_DOMAIN_ID, 로봇: $NAMES/ 도메인 $DOMAINS/ Pi $HOSTS"

if python3 -c 'import rmf_adapter, rmf_building_map_msgs, rmf_task_msgs, yaml' 2> /dev/null \
    && ros2 pkg prefix rmf_traffic_ros2 > /dev/null 2>&1 && ros2 pkg prefix rmf_task_ros2 > /dev/null 2>&1; then
  ok 'Open-RMF'
else
  need 'Open-RMF' 'lessons/19-open-rmf/INSTALL.md 3절의 sudo apt install ros-lyrical-rmf-... 명령'
fi
python3 -c 'import nav2_msgs.action' 2> /dev/null && ok 'nav2_msgs (관제가 Nav2에 목표를 보낼 때 사용)' \
  || need 'nav2_msgs' 'sudo apt install ros-lyrical-nav2-msgs'

image=${NAV2_IMAGE:-$(docker image inspect waffle-pc:lyrical --format '{{.Id}}' 2> /dev/null || true)}
if [[ -n $image ]]; then
  ok 'Nav2: Docker 이미지 (waffle-pc:lyrical) 사용'
elif ros2 pkg prefix nav2_bringup > /dev/null 2>&1; then
  ok 'Nav2: 이 PC에 설치된 Nav2 사용'
else
  need 'Nav2' 'sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup'
fi

rviz=$(env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c 'source /opt/ros/lyrical/setup.bash > /dev/null 2>&1; command -v rviz2' || true)
if [[ -n $rviz ]] && ! ldd "$(readlink -f "$rviz")" 2> /dev/null | grep -q 'not found'; then
  ok 'RViz (apt)'
elif [[ -f ~/ros2_lyrical/install/setup.bash ]]; then
  ok 'RViz (~/ros2_lyrical)'
else
  need 'RViz' 'sudo apt install ros-lyrical-rviz2'
fi

[[ -f ../../turtlebot3_manipulation_bringup/config/nav2.yaml && -f maps/arena_1216_final.yaml ]] \
  && ok '저장소 파일 (nav2.yaml, arena 지도)' \
  || need '저장소 파일' '압축을 저장소 전체 그대로 풀었는지 확인하세요 (Script Bash 와 lessons 가 같은 폴더 아래)'
[[ -f lab_arena.yaml ]] && ok '경로 그래프 lab_arena.yaml' \
  || need '경로 그래프 lab_arena.yaml' "cd $PWD && cp config/arena.yaml lab_arena.yaml"
[[ -n ${DISPLAY:-} ]] && ok '그래픽 화면 (RViz)' || need '그래픽 화면' '원격 접속이 아니라 PC 화면의 터미널에서 실행하세요'

names=($NAMES) domains=($DOMAINS) hosts=($HOSTS) modes=($BRINGUP)
for i in "${!names[@]}"; do
  n=${names[$i]} host=${hosts[$i]}
  if [[ ${modes[$i]} != auto ]]; then
    ok "$n (도메인 ${domains[$i]}): 직접 브링업 로봇. 실행 중에 Pi($host)에서 켤 명령을 보여 줍니다"
    continue
  fi
  if ! ssh -o BatchMode=yes -o ConnectTimeout=5 "$host" true 2> /dev/null; then
    need "$n Pi SSH ($host)" "ssh-copy-id $host   (비밀번호는 직접 입력)"
    continue
  fi
  found=$(ssh -o BatchMode=yes "$host" 'for r in ~/git/waffle-mpx-lyrical ~/waffle_mpx/src; do [ -f $r/tools/lyrical_env.bash ] && break; done
    for ws in $r $(dirname $r) ~/waffle_mpx; do [ -f $ws/install/local_setup.bash ] && break; done
    [ -d $ws/install/turtlebot3_manipulation_bringup ] && echo "build=$ws"
    ls /dev/ttyACM0 /dev/ttyUSB0 > /dev/null 2>&1 && echo devices' 2> /dev/null)
  [[ $found == *build=* ]] && ok "$n Pi 빌드 (${host}: ${found%%$'\n'*})" \
    || need "$n Pi 빌드 ($host)" 'Pi의 ~/git/waffle-mpx-lyrical 또는 ~/waffle_mpx 에서 colcon build (README.md 참고)'
  [[ $found == *devices* ]] && ok "$n Pi 장치 (OpenCR /dev/ttyACM0, 라이다 /dev/ttyUSB0)" \
    || need "$n Pi 장치 ($host)" 'OpenCR·라이다 USB 연결과 전원을 확인하세요'
done

(( missing )) && { echo; echo '위 [필요] 항목을 해결한 뒤 다시 실행하세요.'; exit 1; }
echo; echo '모두 준비됐습니다: bash "Script Bash/real_rmf.bash"'
