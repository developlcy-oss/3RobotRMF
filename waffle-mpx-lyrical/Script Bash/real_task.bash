#!/usr/bin/env bash
# Send a lesson-19 task to the real robots from any terminal (control domain 31). Examples:
#   real_task.bash rotate cw                      every robot one room clockwise (home1->2->3->4->1)
#   real_task.bash rotate ccw --steps 2           counter-clockwise, two rooms
#   real_task.bash patrol goal2 --robot waffle2   one robot to one place (home1-4, goal1-4)
#   real_task.bash patrol home2 --robot waffle2   back to its start position
#   real_task.bash cancel <task id>               task id from the TASK lines of real_rmf.bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
(( $# )) || { sed -n '2,7p' "${BASH_SOURCE[0]}"; exit 2; }
source "$here/rmf_real_env.bash" > /dev/null
exec python3 task.py "$@"
