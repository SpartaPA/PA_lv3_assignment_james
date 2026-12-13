#!/usr/bin/env bash
# 실물 미션 지시 (Pi 의 pi_all.launch.py 가 떠 있을 때, 같은 ROS_DOMAIN_ID 의 아무 PC 에서).
# docs/team_guide.md 3절 "지시". 각 명령은 그 아래 ros2 명령 하나를 부를 뿐이다.
#
#   tools/real/collect.sh pet              # 종류 지정 수거   /mission/collect {classes: [pet], instruction: 'pet 수거'}
#   tools/real/collect.sh can carton       # 여러 종류        (can | pet | carton 만)
#   tools/real/collect.sh all              # 전부 수거        /mission/start
#   tools/real/collect.sh stop             # 멈춤 (대기열까지 비움)  /mission/stop
#   tools/real/collect.sh estop            # E-stop          /safety/estop true (Gate latch + control_master goal 모두 abort)
#   tools/real/collect.sh reset            # E-stop 해제      /safety/reset (이것만 풀림. 미션은 다시 지시)
#   tools/real/collect.sh status           # 상태 한 번       /mission/status --once
#   tools/real/collect.sh eval             # 평가 회차로      ros2 param set /mission_master run_kind eval (지시 "전에")
#   tools/real/collect.sh practice         # 연습 회차로 되돌림 (run_kind practice, 기본)
#
# 소프트웨어 E-stop 은 보조다 — 이상하면 OpenCR 전원부터 끈다 (docs/real_robot_test.md 0절).
# 기다리는 시간: COLLECT_TIMEOUT (기본 20 s). 넘으면 Pi 쪽이 안 떠 있거나 도메인이 다른 것.
set -uo pipefail

TIMEOUT="${COLLECT_TIMEOUT:-20}"
CLASSES=(can pet carton)   # recycle_mission config/mission.yaml classes

usage() { sed -n 2,16p "$0" | sed 's/^# \{0,1\}//'; }

die() { echo "[collect] $*" >&2; exit 1; }

need_ros() {
  command -v ros2 >/dev/null 2>&1 || die "ros2 명령이 없음 — 먼저: source \$WAFFLE_WS/tools/robot_env.bash (README '2. 빌드' 마지막 줄)"
  if [ -z "${ROS_DOMAIN_ID:-}" ]; then
    export ROS_DOMAIN_ID=11   # pi_all·laptop_all 의 domain_id 기본과 같음. 다른 번호면 ROS_DOMAIN_ID=<번호> tools/real/collect.sh ...
    echo "[collect] ROS_DOMAIN_ID 가 비어 있어 11 로 씀" >&2
  fi
  if [ "${1:-}" = iface ]; then
    ros2 interface show recycle_interfaces/srv/Collect >/dev/null 2>&1 \
      || die "recycle_interfaces 를 찾지 못함 — 저장소 install/setup.bash 가 source 되지 않음 (source \$WAFFLE_WS/tools/robot_env.bash)"
  fi
}

# 명령을 TIMEOUT 안에 실행. 시간 초과면 안내
run() {
  echo "+ $*"
  timeout "$TIMEOUT" "$@"
  local rc=$?
  if [ $rc = 124 ]; then
    die "${TIMEOUT}s 안에 응답 없음 — Pi 의 pi_all.launch.py 가 떠 있는지, ROS_DOMAIN_ID(지금 ${ROS_DOMAIN_ID:-없음})가 Pi 와 같은지 확인"
  fi
  return $rc
}

# 서비스 호출 응답에서 success=False 면 실패로 끝낸다
call() {
  local out
  out="$(run ros2 service call "$@")"; local rc=$?
  echo "$out"
  [ $rc = 0 ] || exit $rc
  if grep -q 'success=False' <<<"$out"; then
    die "거부됨 — 위 message 가 사유 (E-stop latch, 들고 있음, /scan 없음, VLA 없음 등)"
  fi
}

[ $# -ge 1 ] || { usage; exit 2; }

case "$1" in
  -h|--help) usage; exit 0 ;;
  all)
    [ $# = 1 ] || die "all 뒤에는 아무것도 붙이지 않음"
    need_ros; call /mission/start std_srvs/srv/Trigger ;;
  stop)
    [ $# = 1 ] || die "stop 뒤에는 아무것도 붙이지 않음"
    need_ros; call /mission/stop std_srvs/srv/Trigger ;;
  estop)
    [ $# = 1 ] || die "estop 뒤에는 아무것도 붙이지 않음"
    need_ros
    # /safety/estop 구독자가 여럿(Gate·control_master·vla_adapter·rosbag)이라 --once 는 Gate 가 연결되기 전에 끝날 수 있다
    # → 2 s 동안 10 Hz 로 보내고, Gate 의 /safety/status 에서 latch 를 확인한다
    timeout 5 ros2 topic pub -r 10 -t 20 /safety/estop std_msgs/msg/Bool "{data: true}" >/dev/null
    st="$(timeout "$TIMEOUT" ros2 topic echo --once /safety/status 2>/dev/null)"
    grep -q 'estop_latched: true' <<<"$st" \
      || die "E-stop 확인 실패 (/safety/status estop_latched 가 true 가 아님) — OpenCR 전원을 끌 것"
    echo "[collect] E-stop 걸림 (estop_latched: true). 해제: $0 reset" ;;
  reset)
    [ $# = 1 ] || die "reset 뒤에는 아무것도 붙이지 않음"
    need_ros; call /safety/reset std_srvs/srv/Trigger
    echo "[collect] 해제됨 — 미션은 이어 하지 않으므로 다시 지시" ;;
  status)
    [ $# = 1 ] || die "status 뒤에는 아무것도 붙이지 않음"
    need_ros; run ros2 topic echo --once /mission/status ;;
  eval|practice)
    [ $# = 1 ] || die "$1 뒤에는 아무것도 붙이지 않음"
    need_ros
    out="$(run ros2 param set /mission_master run_kind "$1")"; echo "$out"
    grep -q 'Set parameter successful' <<<"$out" || die "run_kind 를 $1 로 바꾸지 못함 — 위 출력 확인 (지시 전에 다시)" ;;
  *)
    # 종류 지정 수거
    sel=()
    for c in "$@"; do
      ok=0
      for k in "${CLASSES[@]}"; do [ "$c" = "$k" ] && ok=1; done
      [ $ok = 1 ] || { echo "[collect] 모르는 종류·명령: '$c' (종류는 ${CLASSES[*]} 만)" >&2; usage >&2; exit 2; }
      for s in "${sel[@]}"; do [ "$s" = "$c" ] && die "종류가 두 번: $c"; done
      sel+=("$c")
    done
    need_ros iface
    list="$(IFS=,; echo "${sel[*]}")"
    instruction="$(IFS=' '; echo "${sel[*]}") 수거"
    call /mission/collect recycle_interfaces/srv/Collect "{classes: [${list}], instruction: '${instruction}'}" ;;
esac
