#!/usr/bin/env bash
# Lens-0 에 사진 한 장과 문장 하나를 물어 결과 JSON 한 줄을 출력 파일에 쓴다 (mission_node vlm_check 가 부름, 12-11).
#   scripts/lens_ask.sh <사진> "<문장>" <출력 JSON>
# 결과: {"decision": "found"|"none"|"error", "boxes": [...], "multi_boxes": N(2 개 이상일 때), "answer": ...}
# 모델은 act_pick 과 같은 Lens-0 (~/act_pick_env/env.bash 의 LENS_PY·LENS_WEIGHTS). 한 번 부를 때마다 모델을 올린다 (GPU 약 4 GB)
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
[ $# -eq 3 ] || { echo "사용: lens_ask.sh <사진> \"<문장>\" <출력 JSON>" >&2; exit 2; }
source "$HOME/act_pick_env/env.bash"
"$LENS_PY" "$(dirname "$here")/act_pick/lens_server.py" --selftest "$1" "$2" | tail -1 > "$3"
