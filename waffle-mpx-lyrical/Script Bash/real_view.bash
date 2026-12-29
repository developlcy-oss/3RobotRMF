#!/usr/bin/env bash
# One terminal: relay both robot domains into control domain 31 and open RViz on them.
# Closing RViz or Ctrl+C stops the relay too. Robots: NAMES/DOMAINS from rmf_real_env.bash.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$here/rmf_real_env.bash"
mkdir -p runs
log="$PWD/runs/fleet_view.log"
python3 fleet_view.py --names $NAMES --domains $DOMAINS > "$log" 2>&1 &
relay=$!
trap 'kill -TERM $relay 2>/dev/null; wait $relay 2>/dev/null || true' EXIT  # background jobs ignore SIGINT
sleep 2
kill -0 $relay 2>/dev/null || { cat "$log"; exit 1; }
cat "$log"
# RViz: the apt rviz2 (ros-lyrical-rviz2) if it is installed and complete, else a ~/ros2_lyrical source build
# (on the Docker PC /opt/ros/lyrical has no working rviz2).
rviz_env=/opt/ros/lyrical/setup.bash
rviz=$(env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "source $rviz_env > /dev/null 2>&1; command -v rviz2" || true)  # in a clean environment
if [[ -z $rviz ]] || ldd "$(readlink -f "$rviz")" 2> /dev/null | grep -q 'not found'; then
  rviz_env=~/ros2_lyrical/install/setup.bash
  [[ -f $rviz_env ]] || { echo 'rviz2가 없습니다: sudo apt install ros-lyrical-rviz2' >&2; exit 1; }
fi
env -i HOME="$HOME" DISPLAY="$DISPLAY" XAUTHORITY="${XAUTHORITY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" \
  ROS_DOMAIN_ID="$ROS_DOMAIN_ID" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ${RMW_IMPLEMENTATION:+RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION} \
  RVIZ_ENV="$rviz_env" bash -c 'source "$RVIZ_ENV" && exec rviz2 -d config/fleet_view.rviz'
