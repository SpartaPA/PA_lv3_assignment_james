#!/usr/bin/env bash
# ACT 모델·데이터셋을 Hugging Face 비공개 저장소로 올림 (원본을 가진 PC에서 1회). 2026-12-04
#   먼저 로그인:  hf auth login      (쓰기 권한 토큰, 본인이 직접 입력)
#   bash tools/act_pick/hf/upload_hf.sh                 # 내 계정 아래에 올림
#   HF_NS=<조직이름> bash tools/act_pick/hf/upload_hf.sh  # 팀 조직 아래에 올림
#   ONLY=model bash ...   # model | train | eps | bags 중 하나만
# 저장소가 없으면 비공개(--private)로 새로 만든다. 이미 있으면 공개 여부는 바꾸지 않음.
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HF="${HF:-$(command -v hf || echo "$HOME/waffle_ex/lens0_test/.venv/bin/hf")}"
CKPT="${CKPT:-$HOME/waffle_ex/act_test/runs/recycle_v2/checkpoints/030000/pretrained_model}"
DATA="${DATA:-$HOME/waffle_ex/recycle_vla/data}"

"$HF" auth whoami >/dev/null 2>&1 || { echo "로그인 필요: $HF auth login"; exit 1; }
HFPY="$(dirname "$HF")/python"
NS="${HF_NS:-$("$HFPY" -c 'from huggingface_hub import whoami; print(whoami()["name"])' 2>/dev/null)}"
[ -n "$NS" ] || { echo "계정 이름을 못 읽음 -> HF_NS=<이름> 으로 지정"; exit 1; }

MODEL="$NS/act-pick-recycle-v2"
TRAIN="$NS/recycle-v2-train"
EPS="$NS/recycle-real-eps"
BAGS="$NS/recycle-real-bags"
echo "대상 계정: $NS"
echo "  모델  $MODEL  <- $CKPT"
echo "  학습  $TRAIN  <- $DATA/lerobot/recycle_v2_train"
echo "  에피소드 $EPS <- $DATA/real_eps"
echo "  원본  $BAGS  <- $DATA/real_bags"
read -r -p "모두 비공개로 올림. 계속? [y/N] " ok; [ "$ok" = y ] || exit 1

want() { [ -z "${ONLY:-}" ] || [ "$ONLY" = "$1" ]; }

if want model; then
  test -f "$CKPT/model.safetensors" || { echo "체크포인트 없음: $CKPT"; exit 1; }
  "$HF" upload "$MODEL" "$CKPT" . --repo-type model --private --commit-message "ACT recycle_v2 checkpoint 030000"
  "$HF" upload "$MODEL" "$HERE/MODEL_CARD.md" README.md --repo-type model --private --commit-message "model card"
fi
if want train; then
  "$HF" upload "$TRAIN" "$DATA/lerobot/recycle_v2_train" . --repo-type dataset --private --commit-message "recycle_v2_train (34 ep)"
  "$HF" upload "$TRAIN" "$HERE/DATASET_CARD.md" README.md --repo-type dataset --private --commit-message "dataset card"
fi
if want eps; then
  "$HF" upload "$EPS" "$DATA/real_eps" . --repo-type dataset --private --commit-message "episodes (42)"
  for f in v1_train.txt v1_eval.txt; do "$HF" upload "$EPS" "$DATA/lerobot/$f" "$f" --repo-type dataset --private; done
  "$HF" upload "$EPS" "$HERE/DATASET_CARD.md" README.md --repo-type dataset --private --commit-message "dataset card"
fi
if want bags; then
  "$HF" upload "$BAGS" "$DATA/real_bags" . --repo-type dataset --private --commit-message "raw rosbag2"
  "$HF" upload "$BAGS" "$HERE/DATASET_CARD.md" README.md --repo-type dataset --private --commit-message "dataset card"
fi

echo
echo "완료. 모델 저장소: https://huggingface.co/$MODEL"
echo "install.sh 고정용 -> ACT_HF_REPO=$MODEL"
