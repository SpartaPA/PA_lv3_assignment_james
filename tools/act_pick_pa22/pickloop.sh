#!/usr/bin/env bash
# Usage: pickloop.sh "캔을 집어" "페트병을 집어" -- [pick options...]
#        팀 로봇 설정으로: PICK_ROBOT=pa3 PICK_SCRIPT=tools/act_pick_pa22/pick_robot.sh pickloop.sh "캔을 집어" ... (12-12)
#        pickloop.sh --file commands.txt -- [pick options...]
#        무인 반복 (팀 pick_loop.sh 방식): PICK_AUTO=1 → 집은 물건을 근처 무작위 자리에 내려놓고(--return-to place) 바로 다음 회차.
#        라벨 질문·Enter 없음. HOLD(오류·Gate 거부)면 멈추고, 대상 없음은 건너뛰다 3 번 연속이면 멈춘다. 예: PICK_AUTO=1 PICK_ROBOT=pa3 ... pickloop.sh --file <(yes 캔을 집어 | head -20)
set -euo pipefail
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ ${1:-} == --help ]]; then
  sed -n '2,3p' "$0"
  exit 0
fi
commands=()
if [[ ${1:-} == --file ]]; then
  if [[ $# -lt 2 ]]; then
    echo "Missing command file" >&2
    exit 2
  fi
  mapfile -t commands < "$2"
  shift 2
else
  while [[ $# -gt 0 && $1 != -- ]]; do
    commands+=("$1")
    shift
  done
fi
if [[ ${1:-} == -- ]]; then
  shift
elif [[ $# -gt 0 ]]; then
  echo "Separate pick options with --" >&2
  exit 2
fi
tasks=()
for task in "${commands[@]}"; do
  task=${task%$'\r'}
  if [[ $task =~ [^[:space:]] ]]; then
    tasks+=("$task")
  fi
done
if [[ ${#tasks[@]} -eq 0 ]]; then
  echo "Provide at least one pick command (see --help)" >&2
  exit 2
fi

AUTO=${PICK_AUTO:-0}
# 내려놓는 자리는 다른 종류가 마지막으로 놓인 자리에서 10 cm 밖 (12-12: 캔 위에 페트를 내려놓다 막힘).
# 루프를 다시 시작해도 기억을 유지 (12-12: 재시작 때 지워 페트 4.5 cm 옆에 캔을 내려놓다 막힘). 손으로 물건을 옮겼으면 PICK_PLACE_RESET=1
PLACE_FILE=${PICK_PLACE_FILE:-$HOME/act_pick_data/place_positions.json}
[[ ${PICK_PLACE_RESET:-0} == 1 ]] && rm -f "$PLACE_FILE"
[[ $AUTO == 1 ]] && set -- --return-to place --place-avoid-file "$PLACE_FILE" "$@"
exec 3</dev/tty
end_file=$(mktemp)
trap 'rm -f "$end_file"' EXIT
for ((i = 0; i < ${#tasks[@]}; i++)); do
  code=0
  : > "$end_file"
  episode=$(
    "${PICK_SCRIPT:-$HERE/pick.sh}" "${tasks[i]}" "$@" <&3 | awk -v endf="$end_file" '
      { print > "/dev/stderr"; fflush("/dev/stderr") }
      /^REAL_AUTO_EPISODE: / { path = substr($0, length("REAL_AUTO_EPISODE: ") + 1) }
      /^END / { print $2 > endf }
      END { if (path != "") print path }
    '
  ) || code=$?
  status=$(cat "$end_file")
  if [[ -n $episode && $AUTO == 1 ]]; then
    echo "[auto $((i + 1))/${#tasks[@]}] $episode (pick exit $code)" >&2
  elif [[ -n $episode ]]; then
    python3 "$HERE/label_runs.py" --episode "$episode" <&3
  else
    echo "No recorder episode published (pick exit $code)." >&2
    if [[ $code == 0 ]]; then
      exit 1
    fi
  fi
  # 여러 종류를 번갈아 집을 때 한 종류가 안 보이면 건너뛰고, 연속 3 번 못 찾으면 멈춤 (시야에 아무것도 없음)
  if [[ $AUTO == 1 ]]; then
    # 물건을 쥐기 전에 생기는 일시 멈춤은 다음 회차로 (다음 회차가 시작 자세로 되돌림). 12-12: 관절 값 0.506 s 지연(Wi-Fi)으로 HOLD(stale_frame)
    case $status in
      'HOLD(stale_frame)'|'HOLD(gate_status)'|'HOLD(stream_timeout)'|'HOLD(measure)') code=3 ;;
    esac
    if [[ $code == 3 ]]; then
      misses=$((${misses:-0} + 1))
      (( misses >= 3 )) && { echo "[auto] 3 번 연속 건너뜀 ($status) — 멈춤" >&2; exit 3; }
      echo "[auto] '${tasks[i]}' ${status:-대상 없음} — 건너뜀 ($misses/3)" >&2
    else
      misses=0
    fi
  fi
  case $code in
    0|2|3) ;;
    *) exit "$code" ;;
  esac
  if (( i + 1 < ${#tasks[@]} )) && [[ $AUTO != 1 ]]; then
    read -r -p "Reposition the objects, then press Enter to continue. " <&3
  fi
done
