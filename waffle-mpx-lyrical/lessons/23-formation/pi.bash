#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NAME="${1:-}"
if [[ -z "$NAME" ]]; then
  echo '사용법: bash pi.bash <로봇이름> [--simulate-battery ...]' >&2
  exit 2
fi
shift || true

CONFIG="$SCRIPT_DIR/config/formation.yaml"
if [[ ! -f "$CONFIG" ]]; then
  echo "[Formation] 오류: 설정 파일이 없습니다: $CONFIG" >&2
  exit 1
fi

# 이름은 config의 robots에 있는 것만 허용
mapfile -t KNOWN_NAMES < <(python3 - "$CONFIG" <<'PY'
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1], encoding='utf-8')) or {}
for name in (cfg.get('robots') or {}):
    print(name)
PY
)
if [[ ${#KNOWN_NAMES[@]} -eq 0 ]]; then
  echo "[Formation] 오류: 설정에서 로봇 이름을 읽지 못했습니다: $CONFIG" >&2
  exit 1
fi
name_ok=0
for n in "${KNOWN_NAMES[@]}"; do
  if [[ "$n" == "$NAME" ]]; then
    name_ok=1
    break
  fi
done
if (( name_ok == 0 )); then
  echo "사용법: bash pi.bash <로봇이름> [--simulate-battery ...]" >&2
  echo "허용된 로봇 이름: ${KNOWN_NAMES[*]}" >&2
  exit 2
fi

set +u
source /opt/ros/lyrical/setup.bash || { echo '[Formation] 오류: /opt/ros/lyrical/setup.bash 를 불러오지 못했습니다.' >&2; exit 1; }
set -u

unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ROS_DOMAIN_ID="$(python3 "$SCRIPT_DIR/formation_config.py" domain "$NAME" --config "$CONFIG")"
export ROS_DOMAIN_ID
export WAFFLE_NAME="$NAME"

# FORMATION_PEERS가 미리 설정돼 있지 않으면 config의 host에서 IP를 찾아 설정한다.
if [[ -z "${FORMATION_PEERS+x}" || -z "${FORMATION_PEERS}" ]]; then
  peers=()
  while IFS=' ' read -r peer_name peer_host; do
    [[ -z "$peer_name" ]] && continue
    host_only="${peer_host#*@}"
    ip="$(getent ahostsv4 "$host_only" 2>/dev/null | awk 'NR==1 {print $1}')"
    if [[ -z "$ip" ]]; then
      echo "[Formation] 경고: ${peer_name}(${host_only})의 IP를 찾지 못했습니다. 이 로봇은 공유 통신 대상에서 제외합니다." >&2
      continue
    fi
    if [[ "$ip" == 127.* ]]; then
      echo "[Formation] 경고: ${peer_name}(${host_only})이 루프백 주소(${ip})로 풀렸습니다. 이 로봇은 공유 통신 대상에서 제외합니다." >&2
      continue
    fi
    peers+=("$ip")
  done < <(python3 "$SCRIPT_DIR/formation_config.py" peers "$NAME" --config "$CONFIG")
  if (( ${#peers[@]} > 0 )); then
    FORMATION_PEERS="$(IFS=';'; echo "${peers[*]}")"
  else
    FORMATION_PEERS=""
  fi
  export FORMATION_PEERS
fi

echo "[Formation] 환경: ROS_DOMAIN_ID=$ROS_DOMAIN_ID WAFFLE_NAME=$WAFFLE_NAME FORMATION_PEERS=${FORMATION_PEERS:-'(비어 있음)'}"

simulate=0
for arg in "$@"; do
  if [[ "$arg" == --simulate-battery ]]; then
    simulate=1
    break
  fi
done

if (( simulate == 0 )); then
  controllers=''
  if ! controllers="$(timeout 10 ros2 control list_controllers 2>/dev/null)"; then
    controllers=''
  fi
  active=0
  while IFS= read -r line; do
    if [[ "$line" == *battery_interface_broadcaster* ]]; then
      cleaned="${line//inactive/}"
      if [[ "$cleaned" =~ (^|[^[:alnum:]_])active([^[:alnum:]_]|$) ]]; then
        active=1
      fi
    fi
  done <<< "$controllers"

  if (( active == 0 )); then
    echo '[Formation] battery_interface_broadcaster가 active가 아닙니다. spawner를 실행합니다.' >&2
    if ! timeout 20 ros2 run controller_manager spawner battery_interface_broadcaster \
        --param-file "$SCRIPT_DIR/config/battery_broadcaster.yaml" \
        --controller-manager-timeout 10; then
      echo '[Formation] 경고: 배터리 broadcaster 실행 실패. 브링업이 실행 중인지 확인 후 계속합니다 (배터리는 측정값 없음).' >&2
    fi
  fi
fi

exec python3 "$SCRIPT_DIR/state_node.py" --name "$NAME" --config "$CONFIG" "$@"
