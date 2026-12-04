#!/usr/bin/env bash
# 운반 중 떨어뜨림 → 감지 (Drive/FOLLOW_PATH 실패, 주행 중 상시 감시) → Fail → Retry → 다시 Search 흐름을 Isaac 에서 확인한다.
# (받침대 모드의 바닥 재탐색은 삭제됨 — 떨어진 물품은 다음 Search 가 바닥에서 다시 찾는다)
# 이 스크립트는 지시를 보내지 않는다. 지시는 사람이 명령 창에 말로 (VLM 이 해석한 작업만 미션이 수행).
#   1) TRUTH_HZ=10 sim/console.sh          # Isaac 창 + 명령 창 (VLM 은 sim.env VLM_MODEL)
#   2) 다른 터미널: sim/drop_test.sh        # 운반이 시작되면 2 s 뒤 일부러 떨어뜨리고 결과까지 보여 줌
#   3) 명령 창에 예) "종이팩 수거해줘"
#   sim/drop_test.sh --after 5             # 운반 시작 5 s 뒤 떨어뜨림
#   sim/drop_test.sh --no-drop             # 떨어뜨리지 않고 지켜보기만 (자연 낙하 확인)
#
# 떨어뜨리는 방법: Safety Gate 경유 그리퍼 궤적으로 잠깐 열었다 끝까지 닫는다 (/safety/gripper/follow_joint_trajectory).
# 운반 중 빈손 판정은 "그리퍼가 끝까지 닫힘" 기준이라 다시 닫아야 실제 낙하와 같은 신호가 된다.
# 끝나면 미션 상태와 물품 실제 위치(truth.jsonl)를 출력한다. 시간 상한: --timeout (기본 900 s, 실제 시간).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/common.sh"   # ros_sh · ros_cat · 실행 방식

AFTER=2 DROP=1 TIMEOUT=900
while [ $# -gt 0 ]; do
  case "$1" in
    --after) AFTER="$2"; shift ;;
    --no-drop) DROP=0 ;;
    --timeout) TIMEOUT="$2"; shift ;;
    -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
    *) echo "모르는 옵션: $1" >&2; exit 2 ;;
  esac
  shift
done

ros() { ros_sh "export PYTHONUNBUFFERED=1; $1" 2>/dev/null; }
log() { printf '[drop_test %s] %s\n' "$(date +%H:%M:%S)" "$*"; }
field() { ros "timeout 4 ros2 topic echo --once --field $2 $1" | grep -v '^---' | head -1 | tr -d "'"; }

if ! ros "timeout 4 ros2 topic echo --once --field state /mission/status" | grep -q .; then
  echo "미션이 보이지 않습니다. 먼저 다른 터미널에서 TRUTH_HZ=10 sim/console.sh 로 시뮬레이션을 띄우세요." >&2
  exit 2
fi
START_LINES=$(ros_cat mission.log | wc -l)


T0=$(date +%s)
elapsed() { echo $(( $(date +%s) - T0 )); }

if [ "$DROP" = 1 ]; then
  log "명령 창에서 수거를 지시하세요. 물품을 들고 수거함으로 운반(Drive, drive_target BIN)을 시작할 때까지 기다림..."
  while :; do
    [ "$(elapsed)" -gt "$TIMEOUT" ] && { log "시간 초과 (운반까지 가지 못함)"; break; }
    st=$(field /mission/status state)
    [ "$st" = RUN ] && [ "$(field /mission/status task)" = Drive ] \
      && [ "$(field /mission/status drive_target)" = BIN ] && st=CARRY_TO_BIN
    case "$st" in
      CARRY_TO_BIN)
        if [ "$(field /manipulation/holding data)" = True ]; then
          log "운반 중 (holding true). ${AFTER} s 뒤 그리퍼를 열었다 닫아 떨어뜨림"
          sleep "$AFTER"
          ros "ros2 action send_goal /safety/gripper/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
            '{trajectory: {joint_names: [gripper_left_joint], points: [{positions: [0.019], time_from_start: {sec: 1}}]}}'" \
            | grep -E 'accepted|rejected|status' | tail -1
          sleep 1
          ros "ros2 action send_goal /safety/gripper/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
            '{trajectory: {joint_names: [gripper_left_joint], points: [{positions: [-0.009], time_from_start: {sec: 1}}]}}'" \
            | grep -E 'accepted|rejected|status' | tail -1
          break
        fi ;;
      IDLE|COMPLETE|ERROR)
        # 지시 전 대기(IDLE)는 계속 기다리고, 미션이 한 번 돌았다가 끝났으면 멈춘다
        if [ "${ran:-0}" = 1 ]; then log "운반 전에 미션이 끝남 ($st)"; break; fi ;;
      *) ran=1 ;;
    esac
    sleep 1
  done
fi

log "미션 진행 (떨어뜨림·상태 전환만, 끝나면 멈춤):"
seen=$START_LINES
while :; do
  lines=$(ros_cat mission.log | tail -n +"$((seen + 1))")
  if [ -n "$lines" ]; then
    seen=$((seen + $(printf '%s\n' "$lines" | wc -l)))
    printf '%s\n' "$lines" | grep -E '→|떨어뜨|바닥|못 찾|정지|사이클' \
      | sed -E 's/^\[([A-Z]+)\] \[[0-9.]+\] \[mission_manager\]: /  [\1] /'
  fi
  st=$(field /mission/status state)
  if [ "$st" = IDLE ] || [ "$st" = COMPLETE ] || [ "$st" = ERROR ]; then
    [ "${ran:-0}" = 1 ] && break
  else
    ran=1
  fi
  [ "$(elapsed)" -gt "$TIMEOUT" ] && { log "시간 초과"; break; }
  sleep 2
done

log "결과: $(field /mission/status state) ($(field /mission/status run_outcome)) — $(field /mission/status message)"
log "물품 실제 위치 (truth.jsonl 마지막 줄, map 기준 x y z):"
ros_cat truth.jsonl | tail -1 | python3 -c '
import json, sys
d = json.loads(sys.stdin.read() or "{}")
for k, v in sorted(d.get("objects", {}).items()):
    print("   %s (%.2f, %.2f, %.3f)" % (k, v[0], v[1], v[2]))
print("   로봇 (%.2f, %.2f), 그리퍼 %s" % (d["base"][0], d["base"][1], d.get("grip"))) if "base" in d else None' 2>/dev/null \
  || log "truth.jsonl 을 읽지 못함"
log "수거함 영역: 캔 (0.23, 2.9) · 페트 (0.23, 2.4) · 종이 (0.23, 1.9). z 0.03 근처 = 바닥, 수거함 안이면 x≈0.2"
