#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-}"
if [[ "$MODE" != demo && "$MODE" != live ]]; then
  echo '사용법: bash run.bash demo [fake_robots 인자] | bash run.bash live [monitor 인자]' >&2
  exit 2
fi
shift

# --port는 모니터에만 쓰므로 나머지 인자에서 분리한다.
PORT=3023
ARGS=()
while (( $# )); do
  case "$1" in
    --port=*) PORT="${1#--port=}"; shift ;;
    --port) PORT="${2:?--port 뒤에 번호가 필요합니다}"; shift 2 ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
set -- "${ARGS[@]}"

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
trap cleanup EXIT INT TERM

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

  python3 "$SCRIPT_DIR/monitor.py" --names "${LIVE_NAMES[@]}" --domains "${LIVE_DOMAINS[@]}" --config "$SCRIPT_DIR/config/formation.yaml" --port "$PORT" "$@" &
  PIDS+=("$!")
  wait_server
  echo "[live] http://127.0.0.1:${PORT} 실행 중. Ctrl+C로 종료합니다."
  wait "${PIDS[0]}" || true
fi
