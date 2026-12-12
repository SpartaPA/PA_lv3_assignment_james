#!/usr/bin/env bash
# 2026-12-08: Convert cleaned real_v6 episodes -> LeRobot v3 and train ACT (50K steps).
# - Trims SWEEP/Lens-wait prefix (prepare_real_v6.py)
# - Smooths micro joint jitter (--smooth-window 3) + compresses stationary wait (--compress-still)
# - ColorJitter + SharpnessJitter augmentation (NO RandomAffine, preserves pixel-to-joint accuracy)
set -euo pipefail

# 12-12 pa3: 경로를 환경변수로 바꿀 수 있게 (기본 = pa3 노트북). 원본은 pa22 경로
PY="${PY:-$HOME/act_pick_env/act/.venv/bin/python}"
TRAIN="${TRAIN:-$HOME/act_pick_env/act/.venv/bin/lerobot-train}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PREP="${PREP:-$HERE/prepare_real_v6.py}"
CONV="${CONV:-$HERE/episodes_to_lerobot_cmd.py}"
SRC_DIR="${SRC_DIR:-$HOME/act_pick_data/real_auto}"   # run_recorder 기본 기록 위치
CLEAN_DIR="${CLEAN_DIR:-$HOME/act_pick_data/pa3_clean}"
LEROBOT_DIR="${LEROBOT_DIR:-$HOME/act_pick_data/lerobot/recycle_pa3}"
OUT_DIR="${OUT_DIR:-$HOME/act_models/runs/pa3}"
# 12-12 사용자: 기존 pa22 데이터(89 개)와 섞고, 기존 real_v6 모델에서 이어 학습
BASE_TAR="${BASE_TAR:-$HOME/Downloads/drive-download-20261210T060508Z-1-001/drive/1_필수/lerobot_recycle_v6_ik_1208.tar}"
BASE_DIR="${BASE_DIR:-$HOME/act_pick_data/lerobot/recycle_v6_ik_1208}"
MIX_DIR="${MIX_DIR:-$HOME/act_pick_data/lerobot/recycle_v6_pa3}"
BASE_CKPT="${BASE_CKPT:-$HOME/act_models/real_v6_050000/pretrained_model}"
LOG_FILE="${LOG_FILE:-$HOME/act_models/runs/pa3.log}"

# 12-12 pa3: 바닥은 경기장과 같고 바뀌는 건 조명뿐 → 밝기·대비 0.75~1.25 → 0.6~1.4 로 넓힘
TFS='{"brightness":{"weight":1.0,"type":"ColorJitter","kwargs":{"brightness":[0.6,1.4]}},"contrast":{"weight":1.0,"type":"ColorJitter","kwargs":{"contrast":[0.6,1.4]}},"saturation":{"weight":1.0,"type":"ColorJitter","kwargs":{"saturation":[0.5,1.5]}},"hue":{"weight":1.0,"type":"ColorJitter","kwargs":{"hue":[-0.06,0.06]}},"sharpness":{"weight":1.0,"type":"SharpnessJitter","kwargs":{"sharpness":[0.5,1.5]}}}'

echo "[$(date '+%F %T')] === Waiting for active pickloop / pickd client to finish ==="
while pgrep -f "bin/pickloop|pick_loop\.sh|pickd\.py --client" >/dev/null 2>&1; do
    sleep 5
done
sleep 3

echo "[$(date '+%F %T')] === Step 1/3: Preparing & filtering real_v6 episodes ==="
# 12-12: prepare 기본 --pattern 은 pa22 수집일(20261208*) 이라 pa3 회차가 0 개로 걸러졌음 → EP_GLOB 을 넘김
python3 "$PREP" --pattern "${EP_GLOB:-20261212*}" --src "$SRC_DIR" --out-dir "$CLEAN_DIR" --mask-json "$CLEAN_DIR/mask_axis.json"

echo "[$(date '+%F %T')] === Step 2/3: Converting to LeRobot v3 ($LEROBOT_DIR) ==="
rm -rf "$LEROBOT_DIR"
EPS=("$CLEAN_DIR"/${EP_GLOB:-20261212*})   # 원본: 20261208* (pa22 수집일)
"$PY" "$CONV" \
  --repo-id local/recycle_pa3 \
  --root "$LEROBOT_DIR" \
  --fps 10 \
  --image-size 240x320 \
  --smooth-window 3 \
  --compress-still \
  --mask-axis-json "$CLEAN_DIR/mask_axis.json" \
  "${EPS[@]}"

echo "[$(date '+%F %T')] === Step 2b: 기존 pa22 데이터와 합치기 ($MIX_DIR) ==="
if [ ! -f "$BASE_DIR/meta/info.json" ]; then
  mkdir -p "$(dirname "$BASE_DIR")" && tar xf "$BASE_TAR" -C "$(dirname "$BASE_DIR")"
fi
rm -rf "$MIX_DIR"
"$PY" - "$BASE_DIR" "$LEROBOT_DIR" "$MIX_DIR" <<'PY'
import sys
from pathlib import Path
from lerobot.datasets.aggregate import aggregate_datasets
base, new, mix = map(Path, sys.argv[1:4])
aggregate_datasets(repo_ids=["local/recycle_v6_ik_1208", "local/recycle_pa3"], aggr_repo_id="local/recycle_v6_pa3",
                   roots=[base, new], aggr_root=mix)
print("합친 데이터:", mix)
PY

echo "[$(date '+%F %T')] === Step 3/3: real_v6 에서 이어 학습 (${STEPS:-20000} steps) ==="
systemctl --user stop pickd 2>/dev/null || true
ollama stop qwen3.5:9b 2>/dev/null || true
sleep 2
nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv,noheader || true

rm -rf "$OUT_DIR"
"$TRAIN" \
  --dataset.repo_id=local/recycle_v6_pa3 \
  --dataset.root="$MIX_DIR" \
  --dataset.image_transforms.enable=true \
  "--dataset.image_transforms.tfs=$TFS" \
  --policy.path="$BASE_CKPT" \
  --policy.push_to_hub=false \
  --output_dir="$OUT_DIR" \
  --steps=${STEPS:-20000} \
  --batch_size=16 \
  --save_freq=5000 \
  --log_freq=500 \
  --seed=1 \
  >"$LOG_FILE" 2>&1

echo "[$(date '+%F %T')] === Training done! Restarting pickd ==="
systemctl --user start pickd 2>/dev/null || true
echo "[$(date '+%F %T')] === real_v6 pipeline complete ==="
