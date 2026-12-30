#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
usage() {
  cat >&2 <<'EOF'
사용법:
  bash run.bash demo [--robots 3|4] [fake_robots 인자] [--port 번호]
  bash run.bash live [--control] [monitor 인자] [--port 번호]
  bash run.bash rmf [--robots 3|4] [--port 번호]

  demo          가짜 로봇으로 화면과 순번 판정만 봅니다.
  live          실물 로봇을 보기만 합니다. --control을 붙이면 웹에서 명령을 보냅니다.
  rmf           모의 RMF를 띄워 실물 없이 웹 명령을 시험합니다. 로봇은 기본 4대입니다.
EOF
}
MODE="${1:-}"
if [[ "$MODE" != demo && "$MODE" != live && "$MODE" != rmf ]]; then
  usage
  exit 2
fi
shift

# --port와 --control은 모니터에 그대로 넘기지 않고 run.bash가 처리한다.
PORT=3023
CONTROL=0
ROBOT_COUNT=4
ARGS=()
while (( $# )); do
  case "$1" in
    --port=*) PORT="${1#--port=}"; shift ;;
    --port) PORT="${2:?--port 뒤에 번호가 필요합니다}"; shift 2 ;;
    --control) CONTROL=1; shift ;;
    --robots=*)
      if [[ "$MODE" == rmf ]]; then ROBOT_COUNT="${1#--robots=}"; shift
      else ARGS+=("$1"); shift; fi ;;
    --robots)
      if [[ "$MODE" == rmf ]]; then
        ROBOT_COUNT="${2:?--robots 뒤에 3 또는 4가 필요합니다}"; shift 2
      else
        ARGS+=("$1"); shift
      fi ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
set -- "${ARGS[@]}"
if (( CONTROL )) && [[ "$MODE" != live ]]; then
  echo '오류: --control은 live 모드에서만 쓸 수 있습니다.' >&2
  exit 2
fi

if python3 - "$PORT" <<'PY'
import socket, sys
port = int(sys.argv[1])
s = socket.socket()
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
try:
    s.bind(('127.0.0.1', port))
except OSError:
    raise SystemExit(0)
else:
    s.close()
    raise SystemExit(1)
PY
then
  echo "이미 ${PORT} 포트가 사용 중입니다. 다른 프로세스를 종료한 뒤 다시 실행하세요." >&2
  exit 1
fi

PIDS=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${PIDS[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null || true
    fi
  done
  for pid in "${PIDS[@]}"; do
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

wait_server() {
  local ready=0
  for _ in $(seq 1 100); do
    if python3 -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:${PORT}/api/state', timeout=0.4)" >/dev/null 2>&1; then
      ready=1
      break
    fi
    sleep 0.1
  done
  if (( ready == 0 )); then
    echo '모니터 서버가 준비되지 않았습니다.' >&2
    exit 1
  fi
  if [[ "${NO_BROWSER:-}" != 1 ]]; then
    xdg-open "http://127.0.0.1:${PORT}" >/dev/null 2>&1 || true
  fi
}

if [[ "$MODE" == demo ]]; then
  set +u
  source /opt/ros/lyrical/setup.bash || { echo '[demo] 오류: /opt/ros/lyrical/setup.bash 를 불러오지 못했습니다.' >&2; exit 1; }
  set -u
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  unset ROS_STATIC_PEERS

  # 기본 4대. --robots 3 이면 3대.
  ROBOT_COUNT=4
  prev=""
  for arg in "$@"; do
    if [[ "$arg" == --robots=* ]]; then
      ROBOT_COUNT="${arg#--robots=}"
    elif [[ "$prev" == "--robots" ]]; then
      ROBOT_COUNT="$arg"
    fi
    prev="$arg"
  done
  if [[ "$ROBOT_COUNT" != "3" && "$ROBOT_COUNT" != "4" ]]; then
    echo "[demo] 오류: --robots 는 3 또는 4만 지원합니다: $ROBOT_COUNT" >&2
    exit 2
  fi
  DEMO_NAMES=(waffle1 waffle2 waffle3)
  DEMO_DOMAINS=(71 72 73)
  if [[ "$ROBOT_COUNT" == "4" ]]; then
    DEMO_NAMES=(waffle1 waffle2 waffle3 waffle4)
    DEMO_DOMAINS=(71 72 73 74)
  fi

  python3 "$SCRIPT_DIR/fake_robots.py" --names "${DEMO_NAMES[@]}" --domains "${DEMO_DOMAINS[@]}" "$@" &
  PIDS+=("$!")
  python3 "$SCRIPT_DIR/monitor.py" --demo --names "${DEMO_NAMES[@]}" --domains "${DEMO_DOMAINS[@]}" --config "$SCRIPT_DIR/config/formation.yaml" --port "$PORT" &
  PIDS+=("$!")
  wait_server
  if ! kill -0 "${PIDS[0]}" 2>/dev/null; then
    echo '[demo] 오류: 모의 로봇이 실행되지 않았습니다. 위 메시지를 확인하세요.' >&2
    exit 1
  fi
  echo "[demo] http://127.0.0.1:${PORT} 실행 중. Ctrl+C로 종료합니다."
  wait "${PIDS[1]}" || true
elif [[ "$MODE" == rmf ]]; then
  if (( $# )); then
    echo "[rmf] 오류: 알 수 없는 인자입니다: $*" >&2
    exit 2
  fi
  if [[ "$ROBOT_COUNT" != "3" && "$ROBOT_COUNT" != "4" ]]; then
    echo "[rmf] 오류: --robots는 3 또는 4만 지원합니다: $ROBOT_COUNT" >&2
    exit 2
  fi

  LESSON19="$SCRIPT_DIR/../19-open-rmf"
  set +eu
  # shellcheck disable=SC1091
  source "$LESSON19/env.bash" || { set -u; echo '[rmf] 오류: 19-open-rmf/env.bash를 불러오지 못했습니다.' >&2; exit 1; }
  set -eu
  # env.bash는 cd하지 않는다. demo.py와 같은 LOCALHOST 통신 설정을 쓴다.
  export ROS_DOMAIN_ID=79
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS

  RMF_NAMES=(waffle1 waffle2 waffle3)
  RMF_DOMAINS=(81 82 83)
  if [[ "$ROBOT_COUNT" == "4" ]]; then
    RMF_NAMES+=(waffle4)
    RMF_DOMAINS+=(84)
  fi

  cd "$LESSON19"
  ready=0
  LOG=''
  for attempt in 1 2 3; do
    LOG="$(mktemp "${TMPDIR:-/tmp}/formation-rmf-${attempt}.XXXXXX.log")"
    echo "[rmf] 모의 RMF 시작 시도 ${attempt}/3 (로그: $LOG)"
    # 백그라운드 작업은 SIGINT를 무시하게 되어 RMF가 자식을 정리하지 못하므로 되돌린다.
    env --default-signal=INT python3 -u demo.py --robots "$ROBOT_COUNT" --domain 79 --graph lab_arena.yaml > >(tee "$LOG") 2>&1 &
    demo_pid=$!
    PIDS+=("$demo_pid")
    for _ in {1..50}; do
      if ! kill -0 "$demo_pid" 2>/dev/null; then
        break
      fi
      if grep -q 'READY mock' "$LOG" 2>/dev/null; then
        ready=1
        break
      fi
      sleep 0.5
    done
    if (( ready == 1 )) && kill -0 "$demo_pid" 2>/dev/null; then
      break
    fi
    ready=0
    echo "[rmf] 모의 RMF가 준비되지 않았습니다. 완전히 끈 뒤 다시 시도합니다 (${attempt}/3)." >&2
    if kill -0 "$demo_pid" 2>/dev/null; then
      kill "$demo_pid" 2>/dev/null || true
    fi
    wait "$demo_pid" 2>/dev/null || true
    PIDS=("${PIDS[@]:0:${#PIDS[@]}-1}")
  done
  if (( ready == 0 )); then
    echo "[rmf] 오류: 모의 RMF가 3번 시도 끝에도 준비되지 않았습니다. 로그를 확인하세요: $LOG" >&2
    exit 1
  fi

  python3 "$SCRIPT_DIR/rmf_mock_state.py" --rmf-domain 79 --names "${RMF_NAMES[@]}" --domains "${RMF_DOMAINS[@]}" &
  PIDS+=("$!")
  python3 "$SCRIPT_DIR/monitor.py" --demo --rmf-domain 79 --rmf-mock --names "${RMF_NAMES[@]}" --domains "${RMF_DOMAINS[@]}" --config "$SCRIPT_DIR/config/formation.yaml" --port "$PORT" &
  PIDS+=("$!")
  wait_server
  echo "[rmf] http://127.0.0.1:${PORT} 실행 중 (모의 RMF 명령 시험). Ctrl+C로 종료합니다."
  wait "${PIDS[${#PIDS[@]}-1]}" || true
else
  set +eu
  # shellcheck disable=SC1091
  source "$SCRIPT_DIR/../../Script Bash/rmf_real_env.bash" || { echo '[live] 오류: rmf_real_env.bash 를 불러오지 못했습니다.' >&2; exit 1; }
  set -eu

  # rmf_real_env.bash 가 설정한 NAMES/DOMAINS 사용
  read -r -a LIVE_NAMES <<< "${NAMES:-}"
  read -r -a LIVE_DOMAINS <<< "${DOMAINS:-}"
  if (( ${#LIVE_NAMES[@]} == 0 || ${#LIVE_DOMAINS[@]} == 0 )); then
    echo '[live] 오류: rmf_real_env.bash 에서 NAMES/DOMAINS를 읽지 못했습니다.' >&2
    exit 1
  fi

  RMF_ARGS=()
  if (( CONTROL )); then
    RMF_ARGS=(--rmf-domain "$ROS_DOMAIN_ID")
  fi
  python3 "$SCRIPT_DIR/monitor.py" --names "${LIVE_NAMES[@]}" --domains "${LIVE_DOMAINS[@]}" --config "$SCRIPT_DIR/config/formation.yaml" --port "$PORT" "${RMF_ARGS[@]}" "$@" &
  PIDS+=("$!")
  wait_server
  echo "[live] http://127.0.0.1:${PORT} 실행 중. Ctrl+C로 종료합니다."
  wait "${PIDS[0]}" || true
fi
