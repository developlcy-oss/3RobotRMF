# Source in each real-robot control terminal: Open-RMF on control domain 31, lesson 19 folder.
# The team shares domain 31, so this PC talks only to itself and our own Pis: discovery is
# LOCALHOST plus ROS_STATIC_PEERS = the Pis. Other PCs' RMF on 31 stays invisible both ways.
cd "$(dirname "${BASH_SOURCE[0]}")/../lessons/19-open-rmf" || return 1
source /opt/ros/lyrical/setup.bash || return 1
source ./env.bash || return 1
unset ROS_LOCALHOST_ONLY SESSION_MANAGER
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_RMF:-31}"

# One line per robot: name, Pi ROS domain, Pi SSH target, bringup (auto = over SSH by real_rmf.bash,
# manual = run the printed command on the Pi yourself). Auto needs key login: ssh-copy-id <target>.
# waffleN starts in the homeN room of config/arena.yaml.
ROBOT_TABLE='
waffle1 59 pa22@pa22.local auto
waffle2 60 pa3rpi.local    auto
waffle3 61 pa05@pa05.local auto
waffle4 62 june@papimon.local auto
'
# Robots in this run, e.g. ROBOTS="waffle2 waffle3" while the others are offline.
# SIM=1: Isaac Sim instead of the Pis (real_rmf.bash start_isaac). Three robots by default (assignment PDF), domains
# 70+N so a simulation never meets the real robots, and this PC only (no Pi peers).
if [[ ${SIM:-} == 1 ]]; then
  ROBOTS=${ROBOTS:-waffle1 waffle2 waffle3}
  ROBOT_TABLE=$(for n in 1 2 3 4; do echo "waffle$n $((70 + n)) - sim"; done)
  export USE_SIM_TIME=1
fi
ROBOTS=${ROBOTS:-waffle1 waffle2 waffle3 waffle4}

NAMES='' DOMAINS='' HOSTS='' BRINGUP='' peers=()
for name in $ROBOTS; do
  read -r _ domain host bringup <<< "$(awk -v n="$name" '$1 == n' <<< "$ROBOT_TABLE")"
  [[ -n $domain ]] || { echo "$name 이 ROBOT_TABLE 에 없습니다 (rmf_real_env.bash)." >&2; return 1; }
  NAMES+="$name " DOMAINS+="$domain " HOSTS+="$host " BRINGUP+="$bringup "
  [[ $bringup == sim ]] && continue
  ip=$(getent ahostsv4 "${host#*@}" | awk 'NR==1 {print $1}')
  [[ -n $ip ]] || { echo "$name: ${host#*@} 의 IP를 찾지 못했습니다. Pi 전원과 Wi-Fi를 확인하거나 ROBOTS 에서 빼세요." >&2; return 1; }
  peers+=("$ip")
done
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_STATIC_PEERS="$(IFS=';'; echo "${peers[*]}")"
echo "관제 환경: ROS_DOMAIN_ID=$ROS_DOMAIN_ID  로봇: $NAMES 통신 대상: 이 PC${ROS_STATIC_PEERS:+ + $ROS_STATIC_PEERS}${SIM:+ (Isaac 시뮬레이션)}"
