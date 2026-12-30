#!/usr/bin/env bash
# The whole real-robot run in one terminal (control domain 31):
#   Pi bringup over SSH (logs runs/bringup_<name>.log) -> Nav2 per robot, in Docker if this PC has the
#   PC image waffle-pc:lyrical (docker logs nav2_<name>), else on this PC (runs/nav2_<name>.log); NAV2_MODE=docker|native forces one
#   -> RViz + relay (runs/real_view.log) -> read-only check of map pose and home error
#      (set initial poses in RViz meanwhile) -> Enter allows motion: stop this PC's old control,
#      start the core (runs/core.log) and fleet.py; its log stays on screen.
# Isolated from teammates on domain 31: this PC only talks to itself and our Pis (rmf_real_env.bash).
# Ctrl+C stops fleet.py (it cancels its Nav2 goals), then the core, Nav2 and the bringups.
# Robots: ROBOT_TABLE / ROBOTS in rmf_real_env.bash. Usage: [ROBOTS="waffle2 waffle3"] real_rmf.bash [graph, default lab_arena.yaml]
# SIM=1: the same run on Isaac Sim (sim/arena_scene.py + waffle.launch.py per robot, both in the
# PC image waffle-pc:lyrical, sim/Dockerfile.pc) instead of the Pis; simulation time, domains 71.., this PC only. ISAAC_GUI=1 shows the Isaac window.
# NO_RVIZ=1 skips RViz. ISAAC_RECORD=<folder> saves overview frames for a video (sim/arena_scene.py --record).
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(dirname "$here")"
graph=${1:-lab_arena.yaml}
source "$here/rmf_real_env.bash"
if [[ ! -f $graph ]]; then
  echo "$graph 가 없습니다. cp -n config/arena.yaml lab_arena.yaml 후 실측 좌표를 넣으세요." >&2
  exit 1
fi
names=($NAMES)
domains=($DOMAINS)
args=(--mode nav2 --names "${names[@]}" --domains "${domains[@]}" --graph "$graph")
mkdir -p runs
hosts=($HOSTS)
modes=($BRINGUP)
bringups=() bring_hosts=() nav2s=() native=()
sim=false; [[ ${SIM:-} == 1 ]] && sim=true
# Real Nav2 drops LOCALHOST to reach its Pi; simulated Nav2 keeps it so domains 71.. stay on this PC.
$sim && nav2_env=() || nav2_env=(-u ROS_AUTOMATIC_DISCOVERY_RANGE)

remote_bringup() {  # runs on the Pi: find its checkout and build, then bring the robot up
  cat <<EOF
for r in ~/git/waffle-mpx-lyrical ~/waffle_mpx/src; do [ -f \$r/tools/lyrical_env.bash ] && break; done
for ws in \$r \$(dirname \$r) ~/waffle_mpx; do [ -f \$ws/install/local_setup.bash ] && export WAFFLE_MPX_WS=\$ws && break; done
source \$r/tools/lyrical_env.bash && unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY && export ROS_DOMAIN_ID=$1 && exec ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
EOF
}

# Stops every robot bringup on a Pi: a leftover one fights the new one for the OpenCR port (no odom TF).
# [x]yz patterns never match this command's own shell line, so pkill cannot kill itself.
REMOTE_STOP='launch="[t]urtlebot3_manipulation_bringup robot.launch.py"
nodes="[r]os2_control_node|[s]ingle_coin_d4_node|[r]obot_state_publisher|[r]ealsense2_camera_node|[s]pawner"
pkill -INT -f "$launch"
for _ in $(seq 20); do pgrep -f "$nodes" > /dev/null || break; sleep 0.5; done
pkill -KILL -f "$launch|$nodes" 2> /dev/null; true'

start_isaac() {  # the arena with every robot of this run, each on its own domain; waits for READY
  local root=$(cd ../.. && pwd) gui=(--headless)
  [[ ${ISAAC_GUI:-} == 1 ]] && gui=() && xhost +local: > /dev/null 2>&1
  [[ -n ${ISAAC_RECORD:-} ]] && gui+=(--record "$(realpath -m "$ISAAC_RECORD")")  # absolute: the container starts in $root
  docker rm -f isaac_arena > /dev/null 2>&1 || true
  # --ipc host: Isaac (carb) names its /dev/shm files by the in-container PID, the same every run. Files left
  # by a killed run (or another image's user) abort the next start. Clear them when no Isaac container runs.
  if [[ -z $(docker ps -q --filter ancestor=waffle-pc:lyrical --filter ancestor=nvcr.io/nvidia/isaac-sim:6.2.0) ]]; then
    docker run --rm --ipc host -u 0 --entrypoint bash waffle-pc:lyrical -c 'rm -f /dev/shm/carb-* /dev/shm/sem.carb*'
  fi
  # --ipc host: with LOCALHOST discovery only shared memory carries data between containers and this PC
  # (UDPv4 in the container listed the topics but delivered nothing).
  # No --rm: it once exited within seconds and --rm took the reason with it. The next run removes it.
  # Named volumes keep the RTX shader caches (~450 MB) across runs; without them every start recompiled them
  # for minutes ("not responding" window). The first run after creating the volumes is still slow.
  docker run -d --name isaac_arena --gpus all --network host --ipc host \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e DISPLAY="${DISPLAY:-}" -v /tmp/.X11-unix:/tmp/.X11-unix \
    -e AMENT_PREFIX_PATH=/opt/ros/lyrical -e PYTHONPATH=/opt/ros/lyrical/lib/python3.12/site-packages -e LD_LIBRARY_PATH=/opt/ros/lyrical/lib:/opt/ros/lyrical/lib/x86_64-linux-gnu \
    -v isaac-kit-cache:/isaac-sim/kit/cache -v isaac-compute-cache:/root/.nv/ComputeCache \
    -v isaac-ov-cache:/root/.cache/ov -v isaac-gl-cache:/root/.cache/nvidia/GLCache \
    -v "$root:$root" -w "$root" --entrypoint /isaac-sim/python.sh waffle-pc:lyrical \
    sim/arena_scene.py "${gui[@]}" --graph "$PWD/$graph" --names "${names[@]}" --domains "${domains[@]}" > /dev/null || return 1
  nav2s+=(isaac_arena)
  echo -n 'Isaac Sim 시작 중 (docker logs isaac_arena) '
  for _ in $(seq 150); do
    docker logs isaac_arena 2>&1 | grep -q '^READY' && { echo ' 준비됨'; return 0; }
    [[ $(docker inspect -f '{{.State.Running}}' isaac_arena 2> /dev/null) == true ]] || break
    echo -n .
    sleep 2
  done
  echo ' 실패'; docker logs isaac_arena 2>&1 | grep -v -i warn | tail -15; return 1
}

stop_robots() {
  # Everything in parallel: one by one this took over a minute with no output and looked hung.
  if (( ${#nav2s[@]} )); then
    echo "Nav2 종료 중: ${nav2s[*]}"
    docker stop -t 10 "${nav2s[@]}" > /dev/null 2>&1 || true
  fi
  for pid in "${native[@]}"; do kill -TERM -- -"$pid" 2> /dev/null || true; done
  (( ${#native[@]} )) && sleep 5 && for pid in "${native[@]}"; do kill -KILL -- -"$pid" 2> /dev/null || true; done
  if (( ${#bringups[@]} )); then
    echo "Pi 브링업 종료 중: ${bring_hosts[*]}"
    local stops=()
    for host in "${bring_hosts[@]}"; do
      ssh -o BatchMode=yes -o ConnectTimeout=5 "$host" "$REMOTE_STOP" 2> /dev/null &
      stops+=($!)
    done
    wait "${stops[@]}" 2> /dev/null  # only these: RViz and the relay are background jobs too
    for pid in "${bringups[@]}"; do kill "$pid" 2> /dev/null || true; done
  fi
  (( ${#nav2s[@]} + ${#native[@]} + ${#bringups[@]} )) && echo 'Nav2와 로봇 브링업 종료'
  return 0
}
trap stop_robots EXIT

# Nav2 runs in Docker when this PC has the PC image (waffle-pc:lyrical, sim/Dockerfile.pc), otherwise on this PC
# (apt Nav2). The 12-18 real run used isaac_ros_image: NAV2_IMAGE=isaac_ros_image:latest goes back to it.
NAV2_IMAGE=${NAV2_IMAGE:-$(docker image inspect waffle-pc:lyrical --format '{{.Id}}' 2> /dev/null || true)}
if [[ -z ${NAV2_MODE:-} ]]; then
  if [[ -n $NAV2_IMAGE ]]; then NAV2_MODE=docker
  elif ros2 pkg prefix nav2_bringup > /dev/null 2>&1; then NAV2_MODE=native
  else
    echo 'Nav2가 없습니다. Script Bash/real_check.bash 로 설치 방법을 확인하세요.' >&2
    exit 1
  fi
fi
echo "Nav2 실행 방식: $NAV2_MODE"
read -r -p '로봇 브링업과 Nav2를 시작합니다. 팔이 움직일 수 있으니 주변을 비우세요. [Enter = 시작 / s = 이미 켜져 있음, 건너뜀] ' answer
if [[ $answer != s ]]; then
  if $sim; then
    docker image inspect waffle-pc:lyrical > /dev/null 2>&1 \
      || (cd ../.. && docker build -t waffle-pc:lyrical -f sim/Dockerfile.pc --build-context keys=/usr/share/keyrings .) || exit 1
    start_isaac || exit 1
  fi
  for i in "${!names[@]}"; do
    [[ ${modes[$i]} == auto ]] || continue
    if ! ssh -o BatchMode=yes -o ConnectTimeout=5 "${hosts[$i]}" true; then
      echo "${names[$i]}: ${hosts[$i]} 에 비밀번호 없이 SSH 접속이 안 됩니다. 네트워크와 ssh-copy-id 를 확인하세요." >&2
      exit 1
    fi
  done
  for i in "${!names[@]}"; do
    if [[ ${modes[$i]} == auto ]]; then
      ssh -o BatchMode=yes "${hosts[$i]}" "$REMOTE_STOP" || true  # leftover bringup from an interrupted run
      setsid ssh -tt -o BatchMode=yes "${hosts[$i]}" "$(remote_bringup "${domains[$i]}")" \
        > "runs/bringup_${names[$i]}.log" 2>&1 < /dev/null &
      bringups+=($!) bring_hosts+=("${hosts[$i]}")
      echo "${names[$i]}: ${hosts[$i]} 브링업 (도메인 ${domains[$i]}, 로그 runs/bringup_${names[$i]}.log)"
    elif [[ ${modes[$i]} == sim ]]; then
      # What the Pi runs, with mode:=isaac: ros2_control talks to Isaac over /isaac/* instead of the OpenCR.
      docker rm -f "sim_bringup_${names[$i]}" > /dev/null 2>&1 || true
      # The image holds a built copy of the robot packages; mount the repo's model and launch so edits apply without a rebuild.
      share=/opt/waffle_ws/install/turtlebot3_manipulation_description/share/turtlebot3_manipulation_description
      bring=/opt/waffle_ws/install/turtlebot3_manipulation_bringup/share/turtlebot3_manipulation_bringup
      docker run -d --rm --name "sim_bringup_${names[$i]}" --network host --ipc host -e ROS_DOMAIN_ID="${domains[$i]}" \
        -v "$repo/turtlebot3_manipulation_description/urdf:$share/urdf:ro" -v "$repo/turtlebot3_manipulation_description/meshes:$share/meshes:ro" \
        -v "$repo/turtlebot3_manipulation_description/gazebo:$share/gazebo:ro" -v "$repo/turtlebot3_manipulation_bringup/launch:$bring/launch:ro" \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST --entrypoint bash waffle-pc:lyrical \
        -c 'unset VIRTUAL_ENV && export PATH=/usr/bin:/bin && source /opt/ros/lyrical/setup.bash && source /opt/waffle_ws/install/setup.bash && exec ros2 launch turtlebot3_manipulation_bringup waffle.launch.py' > /dev/null
      nav2s+=("sim_bringup_${names[$i]}")
      echo "${names[$i]}: 시뮬레이션 브링업 (도메인 ${domains[$i]}, 로그 docker logs sim_bringup_${names[$i]})"
    else
      # Manual robots: the operator starts the bringup on the Pi (no SSH from this script).
      echo "${names[$i]}: 직접 브링업하세요. Pi(${hosts[$i]})에서 아래 한 줄 실행:"
      echo "  $(remote_bringup "${domains[$i]}" | tr '\n' ';' | sed 's/;$//; s/;/; /g')"
    fi
  done
  if [[ " ${modes[*]} " == *' manual '* ]]; then
    read -r -p '직접 브링업할 로봇을 모두 켰으면 Enter ' _
  fi
  sleep 20
  # Nav2 reads /scan_filtered (scan_filter.py drops the robot's own body within 12 cm) in its four scan users:
  # AMCL, local and global costmaps, collision monitor. The repository's nav2.yaml itself stays untouched.
  sed -e 's/^\(    scan_topic: \)scan$/\1scan_filtered/' -e 's/^\(          topic: \)scan$/\1scan_filtered/' \
      -e 's/^\(      topic: \)"scan"$/\1"scan_filtered"/' \
      ../../turtlebot3_manipulation_bringup/config/nav2.yaml > runs/nav2_scan_filtered.yaml
  if (( $(grep -c scan_filtered runs/nav2_scan_filtered.yaml) != 4 )); then
    echo 'nav2.yaml 의 scan 토픽 4곳을 바꾸지 못했습니다. 설정 형식이 바뀌었는지 확인하세요.' >&2
    exit 1
  fi
  # Same launch as turtlebot3_manipulation_bringup/navigation.launch.py, with the filtered parameters.
  nav2_args="map:=$PWD/maps/arena_1216_final.yaml params_file:=$PWD/runs/nav2_scan_filtered.yaml use_sim_time:=$sim use_keepout_zones:=false use_speed_zones:=false"
  start_nav2() {  # $1 = robot index
    local i=$1 n="nav2_${names[$1]}"
    if [[ $NAV2_MODE == docker ]]; then
      docker rm -f "$n" > /dev/null 2>&1 || true
      # UDP only: Fast DDS shared memory does not cross the container boundary (maps never arrived).
      # Also reach the Pi by address: Wi-Fi multicast discovery is unreliable (Nav2 saw no /scan publisher).
      # Keep the default discovery range here; LOCALHOST in the container cut this PC off from Nav2's output.
      # Simulation: everything is on this PC, so LOCALHOST + shared memory (--ipc host), like the sim containers.
      local dds=(-e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 -e ROS_STATIC_PEERS="${peers[$i]}")
      $sim && dds=(--ipc host -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
      docker run -d --rm --name "$n" --network host -e ROS_DOMAIN_ID="${domains[$i]}" "${dds[@]}" \
        -v "$PWD:$PWD:ro" --entrypoint bash "$NAV2_IMAGE" \
        -c "unset VIRTUAL_ENV && export PATH=/usr/bin:/bin && source /opt/ros/lyrical/setup.bash && (python3 $PWD/scan_filter.py &) && exec ros2 launch nav2_bringup bringup_launch.py $nav2_args" > /dev/null
      [[ " ${nav2s[*]} " == *" $n "* ]] || nav2s+=("$n")
    else
      # Its own session so stop_robots can end Nav2 and the filter together.
      setsid env "${nav2_env[@]}" ROS_DOMAIN_ID="${domains[$i]}" ROS_STATIC_PEERS="${peers[$i]}" \
        bash -c "(python3 scan_filter.py &) && exec ros2 launch nav2_bringup bringup_launch.py $nav2_args" \
        > "runs/$n.log" 2>&1 < /dev/null &
      native[$i]=$!
    fi
  }
  node_active() {  # $1 = robot index, $2 = Nav2 node; true when that lifecycle node is active
    local cmd="unset VIRTUAL_ENV && export PATH=/usr/bin:/bin && source /opt/ros/lyrical/setup.bash && timeout 5 ros2 lifecycle get /$2 2> /dev/null"
    if [[ $NAV2_MODE == docker ]]; then
      docker exec -e ROS_DOMAIN_ID="${domains[$1]}" "nav2_${names[$1]}" bash -c "$cmd" 2> /dev/null | grep -q '^active'
    else
      env "${nav2_env[@]}" ROS_DOMAIN_ID="${domains[$1]}" ROS_STATIC_PEERS="${peers[$1]}" \
        bash -c "$cmd" | grep -q '^active'
    fi
  }
  wait_active() {  # $1 = robot index, $2 = node, $3 = seconds. A single query can fail on a healthy
    local end=$((SECONDS + $3))   # node, so only a success counts and the deadline decides failure.
    while (( SECONDS < end )); do
      node_active "$1" "$2" && return 0
      echo -n .
      sleep 1
    done
    return 1
  }
  # One at a time: started together, one Nav2 now and then never brought up map_server/AMCL under the
  # load. Then its start pose goes in right away, since navigation gives up when map -> base_link is
  # missing for about a minute. A robot whose AMCL or bt_navigator stays down gets one fresh restart.
  for i in "${!names[@]}"; do
    for attempt in 1 2; do
      (( attempt == 2 )) && [[ $NAV2_MODE == native ]] && { kill -TERM -- -"${native[$i]}" 2> /dev/null; sleep 3; }
      start_nav2 "$i"
      echo -n "${names[$i]}: Nav2 시작 (시도 $attempt) 위치 추정 "
      if ! wait_active "$i" amcl 45; then echo ' 안 켜짐'; continue; fi
      echo -n ' 준비됨, 출발 위치 '
      python3 initial_pose.py --graph "$graph" --names "${names[$i]}" --domains "${domains[$i]}" > /dev/null || true
      echo -n '보냄, 경로 계획 '
      if wait_active "$i" bt_navigator 60; then echo ' 준비됨'; break; fi
      echo ' 안 켜짐'
    done
    [[ $NAV2_MODE == docker ]] && echo "  (로그: docker logs nav2_${names[$i]})" || echo "  (로그: runs/nav2_${names[$i]}.log)"
  done
fi

viewing=false
for pid in $(pgrep -u "$(id -u)" -f 'fleet_view\.py' || true); do
  tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" && viewing=true
done
if ! $viewing && [[ ${NO_RVIZ:-} != 1 ]]; then  # NO_RVIZ=1: no RViz (e.g. Isaac GUI only)
  # Its own session: RViz stays open after this script ends; closing RViz stops the relay.
  setsid bash "$here/real_view.bash" > runs/real_view.log 2>&1 < /dev/null &
  echo "RViz와 중계를 띄웁니다. 2D Pose Estimate 버튼은 왼쪽부터 waffle1, waffle2, waffle3, waffle4 (이번 실행: ${names[*]})"
  sleep 4
fi

# Robots stand in their homeN rooms facing +x, so AMCL gets that start pose without clicking in RViz.
set_start() { python3 initial_pose.py --graph "$graph" --names "${names[@]}" --domains "${domains[@]}" || true; }
set_start
echo '스캔이 벽과 어긋난 로봇만 RViz 2D Pose Estimate로 고치세요 (버튼 왼쪽부터 waffle1~4, 빨간 축 = 로봇 정면).'
while true; do
  # Read-only fleet.py does not enforce the start distance; check home_error here like --enable-motion does.
  if python3 fleet.py "${args[@]}" | tee runs/check.log && ! grep -q 'home_error' runs/check.log; then
    echo '위치 확인 실패: 로봇 위치를 읽지 못했습니다.'
    read -r -p '[Enter = 다시 확인 / p = 출발 위치 다시 보내기 / q = 종료] ' answer
  elif awk -F'home_error=' '/home_error=/ {if ($2+0 > 0.35) bad=1} END {exit !bad}' runs/check.log; then
    echo '출발점에서 0.35 m 넘게 떨어진 로봇이 있습니다. 로봇을 배치 그림 자리로 옮긴 뒤 p 를 누르세요.'
    read -r -p '[Enter = 다시 확인 / p = 출발 위치 다시 보내기 / q = 종료] ' answer
  elif grep -q 'home_error' runs/check.log; then
    read -r -p '위치 확인 통과. 주행을 허용할까요? [Enter = 허용 / r = 다시 확인 / q = 종료] ' answer
    [[ -z $answer ]] && break
  else
    echo '위치 확인 실패. 로봇이 출발 방에서 오른쪽을 보고 있는지, RViz 스캔이 벽과 맞는지 확인하세요.'
    read -r -p '[Enter = 다시 확인 / p = 출발 위치 다시 보내기 / q = 종료] ' answer
  fi
  [[ $answer == [qQ] ]] && exit 0
  [[ $answer == [pP] ]] && set_start
done

# 1. This PC's leftovers on this domain only (robot Nav2 domains and the RViz relay are untouched).
mine=()
for pid in $(pgrep -u "$(id -u)" -f 'rmf_traffic_schedule|rmf_traffic_blockade|mutex_group_supervisor|rmf_task_dispatcher|core\.launch\.py|fleet\.py|task\.py' || true); do
  [[ $pid == $$ ]] && continue
  domain=$(tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p' || true)
  [[ $domain == "$ROS_DOMAIN_ID" ]] && mine+=("$pid")
done
if (( ${#mine[@]} )); then
  echo "이 PC의 기존 관제(도메인 $ROS_DOMAIN_ID)를 종료합니다: ${mine[*]}"
  kill -INT "${mine[@]}" 2>/dev/null || true
  for _ in $(seq 50); do
    alive=$(ps -o pid= -p "$(IFS=,; echo "${mine[*]}")" | wc -l || true)
    (( alive == 0 )) && break
    sleep 0.1
  done
  kill -KILL "${mine[@]}" 2>/dev/null || true
  sleep 1
fi

# 2. Other PCs' control systems on the shared domain are invisible (see rmf_real_env.bash).

# 3. Core in its own session so Ctrl+C reaches fleet.py first; the trap stops the core afterwards.
mkdir -p runs
setsid ros2 launch "$PWD/core.launch.py" > runs/core.log 2>&1 &
core=$!
stop_core() {
  # Background jobs ignore SIGINT, so stop the core's whole session with SIGTERM, then force it.
  kill -TERM -- -$core 2>/dev/null || { stop_robots; return 0; }
  for _ in $(seq 100); do kill -0 $core 2>/dev/null || break; sleep 0.1; done
  kill -KILL -- -$core 2>/dev/null || true
  echo '관제 코어 종료'
  stop_robots
}
trap stop_core EXIT
sleep 3
kill -0 $core 2>/dev/null || { tail -20 runs/core.log; exit 1; }
echo "관제 코어 실행 중 (로그 runs/core.log). 주행을 허용합니다: ${names[*]} (도메인 ${domains[*]})"
# fleet.py can hang inside RMF's C++ discovery before READY, where Ctrl+C is not handled. Nothing has been
# sent to Nav2 yet at that point, so a watchdog kills it after 60 s and the loop below offers a restart.
watch_ready() {
  for _ in $(seq 60); do
    sleep 1
    grep -q '^READY' runs/fleet_live.log 2> /dev/null && return
  done
  echo '60초 안에 READY가 나오지 않아 관제를 끊습니다 (주행 목표는 아직 보내지 않은 상태).' >&2
  pkill -KILL -f 'fleet\.py --mode nav2 .*--enable-motion'
}
start_fleet() {
  : > runs/fleet_live.log
  watch_ready &
  local watchdog=$!
  # tee -i ignores Ctrl+C so fleet.py can still print its goal cancellations.
  python3 -u fleet.py "${args[@]}" --enable-motion 2>&1 | tee -i runs/fleet_live.log
  local status=${PIPESTATUS[0]}
  kill "$watchdog" 2> /dev/null || true
  return "$status"
}
# A failure here (lost TF, Nav2 fault, hang) keeps the robots up so the operator can re-check and retry.
until start_fleet; do
  read -r -p '관제가 멈췄습니다. 위 메시지를 확인하세요. [Enter = 다시 시작 / q = 전체 종료] ' answer
  [[ $answer == [qQ] ]] && break
done
