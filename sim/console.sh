#!/usr/bin/env bash
# Isaac Sim + ROS 스택을 띄우고, 준비되면 자연어 명령 입력 창을 연다.
# 실행 방식(직접 설치 native / docker)은 sim/sim.env. VLM 은 sim.env 의 VLM_MODEL (또는 VLM_MODEL=모델 sim/console.sh).
#   sim/console.sh                      # Isaac 창(GUI) + 명령 창
#   sim/console.sh --headless           # 창 없이
#   sim/console.sh --scenario p3_round001_bypass
#   sim/console.sh --headless --act     # PICK 을 ACT 로 (Lens-0 조준 + ACT, 기본 꺼짐). sim/act_data/README.md "미션에서 ACT 집기"
#   (그 밖의 옵션은 sim/run.sh 로 그대로 넘어간다)
#
# 명령 창에서:
#   페트병 수거해줘 / Space3 캔 치워 / 다 치워 / Space2로 가 / 앞에 뭐가 보여? / 멈춰 / 위험해
#   (움직이는 명령은 해석 결과를 보여 주고 y 로 확인. 실행 중에 새 수거 지시를 하면 대기열에 들어감)
#   :상태   미션 상태·회차·최근 진행  :로그   최근 미션 로그 20줄
#   :평가 / :연습   다음 회차부터 평가(eval) / 연습(practice) 로 기록 (진행 중 회차는 그대로). 프롬프트에 [eval] 표시
#   :개입 [종류] 사유   사람이 손댄 것을 지금 회차에 기록 (자율 성공에서 제외). 종류: reinstruct select_target
#                      reposition_object reposition_robot manual_drive manual_arm other (생략하면 other)
#   :끝     시뮬레이션 정리하고 종료 (Ctrl-D 도 같음)
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/common.sh"   # 설정·실행 방식·ros_sh·ros_cat

# 내부용: 미션이 IDLE·COMPLETE·ERROR 가 되면 이유를 띄운다 (VLM 확인 실패·보류로 멈춰 다시 지시를 기다릴 때 등). 떨어뜨림도
if [ "${1:-}" = --watch-status ]; then
  ros_sh "export PYTHONUNBUFFERED=1; ros2 topic echo /mission/status" 2>/dev/null \
    | awk '/^state:/ {st=$2} /^message:/ {sub(/^message: /, ""); msg=$0}
           /^run_id:/ {rid=$2; gsub(/\x27/, "", rid)} /^run_outcome:/ {out=$2; gsub(/\x27/, "", out)}
           /^---/ { key=st "|" msg "|" out
             if (key != last) { if (last != "" && (st == "IDLE" || st == "COMPLETE" || st == "ERROR" || msg ~ /떨어뜨/)) { gsub(/^\x27|\x27$/, "", msg)
                 kind = rid ~ /-eval-[0-9]+$/ ? "eval" : (rid ~ /-practice-[0-9]+$/ ? "practice" : "회차 없음")
                 run = rid == "" ? "" : " (회차 " rid (out == "" ? "" : ", 결과 " out) ")"
                 printf "\n[미션][%s] %s: %s%s\n명령> ", kind, st, msg, run; fflush() }
               last = key } }'
  exit 0
fi

SCENARIO=p3_round001 GUI=--gui EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --headless) GUI= ;;
    --scenario) SCENARIO="$2"; shift ;;
    --act) EXTRA+=("$1"); echo "ACT 집기 켬: 미션 PICK 을 Lens-0 + ACT 로 (act_pick_server, 집을 때만 Lens 를 GPU 에 올림)" ;;
    *) EXTRA+=("$1") ;;
  esac
  shift
done

if [ "$SIM_MODE" = docker ]; then
  command -v docker >/dev/null || { echo "호스트 터미널에서 실행하세요 (컨테이너 안이 아니라)" >&2; exit 2; }
fi
echo "VLM: $VLM_MODEL · 명령 해석: $SAY_MODEL ($OLLAMA_URL) · 실행 방식: $SIM_MODE"
if pgrep -f "sim/run.sh" >/dev/null; then
  echo "시뮬레이션이 이미 실행 중입니다 (pgrep -af sim/run.sh). 그 터미널에서 Ctrl-C 로 끝낸 뒤 다시 실행하세요." >&2
  exit 2
fi

LOG="$HERE/runs/_console.out"
mkdir -p "$HERE/runs"
echo "시뮬레이션 시작 ($SCENARIO${GUI:+, Isaac 창}) — 1~2 분 걸립니다. 진행: $LOG"
# run.sh 는 자기 프로세스 그룹에서 (Ctrl-C 를 명령 창이 받도록)
setsid "$HERE/run.sh" --scenario "$SCENARIO" $GUI --no-mission "${EXTRA[@]}" > "$LOG" 2>&1 < /dev/null &
RUN_PID=$!

# 감시자 (별도 세션): console.sh 가 정리 trap 없이 끝나도 (창 강제 종료·SIGKILL·trap 이 기다리는 중 종료 등)
# 시뮬레이션이 GPU 를 잡고 남지 않게 run.sh 를 끝낸다. 2026-12-01 창을 닫았는데 run.sh 가 남은 일 (todo 17절).
# console.sh 가 정상 종료하면 stop_sim 이 먼저 run.sh 를 끝내므로 감시자는 할 일 없이 나간다.
setsid bash -c '
  console=$1 run=$2
  while kill -0 "$console" 2>/dev/null && kill -0 "$run" 2>/dev/null; do sleep 2; done
  kill -0 "$run" 2>/dev/null || exit 0                 # 시뮬레이션이 먼저 끝남
  sleep 5                                              # console.sh 의 stop_sim 이 돌고 있을 수 있음
  kill -0 "$run" 2>/dev/null || exit 0
  kill -TERM "$run" 2>/dev/null
  for _ in $(seq 1 60); do kill -0 "$run" 2>/dev/null || exit 0; sleep 1; done
  kill -KILL -- "-$run" 2>/dev/null || kill -KILL "$run" 2>/dev/null' \
  console-watchdog "$$" "$RUN_PID" < /dev/null > /dev/null 2>&1 &

stop_sim() {
  [ -n "${WATCH_PID:-}" ] && kill -- "-$WATCH_PID" 2>/dev/null
  if kill -0 "$RUN_PID" 2>/dev/null; then
    echo "시뮬레이션 정리 중..."
    kill -TERM "$RUN_PID" 2>/dev/null
    for _ in $(seq 1 60); do kill -0 "$RUN_PID" 2>/dev/null || break; sleep 1; done
    if kill -0 "$RUN_PID" 2>/dev/null; then  # 정리가 걸리면 그룹째 끝낸다 (시뮬레이션이 GPU 를 잡고 남지 않게)
      echo "정리가 60 s 넘게 걸려 강제 종료합니다"
      kill -KILL -- -"$RUN_PID" 2>/dev/null || kill -KILL "$RUN_PID" 2>/dev/null
    fi
  fi
  echo "종료. 결과: $(grep -o '결과: .*' "$LOG" | tail -1)"
}
trap 'stop_sim; exit 0' EXIT
trap 'exit 0' HUP TERM  # 터미널을 닫아도 EXIT 에서 시뮬레이션을 정리
trap 'echo; echo "(명령 입력 중 Ctrl-C 는 무시합니다. 끝내려면 :끝)"' INT

# 준비될 때까지
while ! grep -q 'Ctrl-C 로 정리합니다' "$LOG" 2>/dev/null; do
  if ! kill -0 "$RUN_PID" 2>/dev/null || grep -q '중단:' "$LOG" 2>/dev/null; then
    echo "시뮬레이션이 뜨지 않았습니다:" >&2
    tail -5 "$LOG" >&2
    exit 1
  fi
  sleep 3
  printf '.'
done
echo
echo "준비 완료. 자연어로 명령하세요 (:상태 :로그 :평가 :연습 :개입 :끝)."
echo "(알아듣지 못한 명령은 실행하지 않고 다시 묻습니다. 미션이 멈추거나 끝나면 [미션] 으로 알립니다)"

setsid "$0" --watch-status < /dev/null &   # 자기 프로세스 그룹 → 끝낼 때 그룹째 정리
WATCH_PID=$!

ros() { ros_sh "export PYTHONUNBUFFERED=1; $1" 2>/dev/null; }

# 다음 회차의 종류 (mission_master 파라미터 run_kind). 프롬프트와 [미션] 알림에 늘 보인다
run_kind_now() { ros "timeout 5 ros2 param get /mission_master run_kind" | sed -n 's/^String value is: //p'; }
RUN_KIND=$(run_kind_now); RUN_KIND=${RUN_KIND:-?}
echo "회차 종류: [$RUN_KIND] — 평가 회차는 지시 전에 :평가 (연습으로 되돌리기 :연습)"

while true; do
  if ! kill -0 "$RUN_PID" 2>/dev/null; then
    echo "시뮬레이션이 끝났습니다:"; tail -3 "$LOG"; exit 1
  fi
  IFS= read -r -e -p "명령[$RUN_KIND]> " line || break
  line="${line#"${line%%[![:space:]]*}"}"
  [ -z "$line" ] && continue
  history -s "$line"
  case "$line" in
    :끝|:q|:quit|:exit) break ;;
    :상태|:status)
      echo "다음 회차 종류: [$RUN_KIND]"
      ros "timeout 5 ros2 topic echo /mission/status --once" \
        | grep -E '^(state|task|action|drive_target|message|run_id|run_active|run_outcome|interventions):'
      ros_cat mission.log | grep -E '→|대기|집을' | tail -5 \
        | sed -E 's/^\[[A-Z]+\] \[[0-9.]+\] \[mission_master\]: /  /' ;;
    :로그|:log)
      ros_cat mission.log | tail -20 | sed -E 's/^\[([A-Z]+)\] \[[0-9.]+\] \[mission_master\]: /  [\1] /' ;;
    :개입*|:intervention*)
      rest="${line#* }"; [ "$rest" = "$line" ] && rest=""
      kind=other
      case "${rest%% *}" in
        reinstruct|select_target|reposition_object|reposition_robot|manual_drive|manual_arm|other)
          kind="${rest%% *}"; [ "$rest" = "$kind" ] && rest="" || rest="${rest#* }" ;;
      esac
      if [ -z "$rest" ]; then echo "사유를 적어 주세요. 예) :개입 reposition_object 병이 넘어져 세움"; continue; fi
      rest="${rest//\\/\\\\}"; rest="${rest//\"/\\\"}"
      ros "ros2 service call /mission/intervention recycle_interfaces/srv/Intervention $(printf %q "{kind: $kind, reason: \"$rest\"}")" ;;
    :평가|:eval|:연습|:practice)
      case "$line" in :평가|:eval) want=eval ;; *) want=practice ;; esac
      if ros "timeout 5 ros2 param set /mission_master run_kind $want" | grep -q successful; then
        RUN_KIND=$want; echo "다음 회차부터 [$want] (진행 중 회차는 시작할 때 종류 그대로)"
      else
        RUN_KIND=$(run_kind_now); RUN_KIND=${RUN_KIND:-?}; echo "바꾸지 못함 — 지금 [$RUN_KIND]"
      fi ;;
    :*) echo "모르는 명령: $line (:상태 :로그 :평가 :연습 :개입 :끝)" ;;
    *) "$HERE/say.sh" "$line" ;;
  esac
done
