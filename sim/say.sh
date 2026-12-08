#!/usr/bin/env bash
# 자연어로 시뮬레이션 로봇에 명령 (VLM 이 정해진 동작 중 하나로 해석 → 확인 → 실행). sim/run.sh 가 떠 있을 때.
#   sim/say.sh "Space2 로 가"            # Nav2 이동 (실행 전 확인)
#   sim/say.sh "페트병 수거해줘"         # 페트병만 집어 페트 수거함에 (실행 전 확인)
#   sim/say.sh "다 치워줘"               # 전부 수거 미션 (실행 전 확인)
#   sim/say.sh "멈춰"                    # 미션 정지 (바로)
#   sim/say.sh "앞에 뭐가 보여?"         # 카메라 장면 질문 (sim/ask_vlm.sh)
#   sim/say.sh --dry-run "캔 수거함 앞으로"   # 해석만
#   sim/say.sh -y "시작 구역으로 돌아가"  # 확인 생략
# 동작·장소 목록과 안전 규칙: sim/say.py 맨 위
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/common.sh"   # SAY_MODEL(명령 해석)·OLLAMA_URL·실행 방식 (sim/sim.env)
export SIM_MODE ENV_ROS ROS_CONTAINER="${ROSC:-}" P3_ASSETS="${P3_ASSETS:-}"
[ -n "$P3_ASSETS" ] || unset P3_ASSETS
# 해석 기록을 미션·VLM 과 같은 회차 뿌리 폴더에 (run.sh 가 log_dir·vlm_log_dir 로 주는 $ROS_WORK)
export LV3_RUN_DIR="${LV3_RUN_DIR:-$ROS_WORK}"
# sim/run.sh --act 실행 중이면 해석 모델을 CPU 로: Lens-0 (4.2 GB) 가 GPU 에 계속 있어 4b 모델 (약 4 GB) 이 들어가지 않는다.
# 12-08 sim/say_bench.py 18 문장: qwen3-vl:4b-instruct CPU 18/18·중앙 7.3 s (첫 적재 21 s) — sim/act_data/README.md "명령 해석"
if [ -f "${TMPDIR:-/tmp}/lv3-sim-$(id -un).act" ] && [ -z "${SAY_NUM_GPU+x}" ]; then
  export SAY_NUM_GPU=0
  echo "(ACT 실행 중: 명령 해석을 CPU 로 — 약 7 s)"
fi
exec python3 "$HERE/say.py" "$@"
