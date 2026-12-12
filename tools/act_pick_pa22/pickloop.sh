#!/usr/bin/env bash
# Usage: pickloop.sh "캔을 집어" "페트병을 집어" -- [pick options...]
#        팀 로봇 설정으로: PICK_ROBOT=pa3 PICK_SCRIPT=tools/act_pick_pa22/pick_robot.sh pickloop.sh "캔을 집어" ... (12-12)
#        pickloop.sh --file commands.txt -- [pick options...]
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

exec 3</dev/tty
for ((i = 0; i < ${#tasks[@]}; i++)); do
  code=0
  episode=$(
    "${PICK_SCRIPT:-$HERE/pick.sh}" "${tasks[i]}" "$@" <&3 | awk '
      { print > "/dev/stderr"; fflush("/dev/stderr") }
      /^REAL_AUTO_EPISODE: / { path = substr($0, length("REAL_AUTO_EPISODE: ") + 1) }
      END { if (path != "") print path }
    '
  ) || code=$?
  if [[ -n $episode ]]; then
    python3 "$HERE/label_runs.py" --episode "$episode" <&3
  else
    echo "No recorder episode published (pick exit $code)." >&2
    if [[ $code == 0 ]]; then
      exit 1
    fi
  fi
  case $code in
    0|2|3) ;;
    *) exit "$code" ;;
  esac
  if (( i + 1 < ${#tasks[@]} )); then
    read -r -p "Reposition the objects, then press Enter to continue. " <&3
  fi
done
