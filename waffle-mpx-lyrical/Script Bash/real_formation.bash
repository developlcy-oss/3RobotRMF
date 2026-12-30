#!/usr/bin/env bash
# 실물 편대 Task: 배터리 이탈, 충전 대기, 자동 복귀, 편대 합류. real_rmf.bash가 READY가 된 뒤 다른 터미널에서 실행한다.
#   real_formation.bash run              상태를 모으고 start를 기다린다 (이 터미널은 켜 둔다)
#   real_formation.bash start            편대 주행 시작, 오류 확인 뒤 재개
#   real_formation.bash leave waffle2    복귀 명령: 충전 위치로 보낸다
#   real_formation.bash return waffle2   완충 전에 편대로 되돌린다
#   real_formation.bash stop             새 이동을 멈춘다
# 기본은 waffle1~3 세 대다. real_rmf.bash와 pi.bash에도 같은 ROBOTS를 붙여야 순번이 정해진다.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
(( $# )) || { sed -n '2,8p' "${BASH_SOURCE[0]}"; exit 2; }
export ROBOTS=${ROBOTS:-waffle1 waffle2 waffle3}
source "$here/rmf_real_env.bash" > /dev/null || exit 1  # || 가 있어야 Pi를 못 찾은 이유가 출력된다
cd "$here/../lessons/23-formation"
if [[ $1 == run ]]; then
  shift
  exec python3 formation_task.py run --names $NAMES --domains $DOMAINS "$@"
fi
exec python3 formation_task.py "$@"
