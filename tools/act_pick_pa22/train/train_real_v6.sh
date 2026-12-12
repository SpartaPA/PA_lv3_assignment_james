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
LOG_FILE="${LOG_FILE:-$HOME/act_models/runs/pa3.log}"

TFS='{"brightness":{"weight":1.0,"type":"ColorJitter","kwargs":{"brightness":[0.75,1.25]}},"contrast":{"weight":1.0,"type":"ColorJitter","kwargs":{"contrast":[0.75,1.25]}},"saturation":{"weight":1.0,"type":"ColorJitter","kwargs":{"saturation":[0.5,1.5]}},"hue":{"weight":1.0,"type":"ColorJitter","kwargs":{"hue":[-0.06,0.06]}},"sharpness":{"weight":1.0,"type":"SharpnessJitter","kwargs":{"sharpness":[0.5,1.5]}}}'

echo "[$(date '+%F %T')] === Waiting for active pickloop / pickd client to finish ==="
while pgrep -f "bin/pickloop|pick_loop\.sh|pickd\.py --client" >/dev/null 2>&1; do
    sleep 5
done
sleep 3

echo "[$(date '+%F %T')] === Step 1/3: Preparing & filtering real_v6 episodes ==="
python3 "$PREP" --src "$SRC_DIR" --out-dir "$CLEAN_DIR" --mask-json "$CLEAN_DIR/mask_axis.json"

echo "[$(date '+%F %T')] === Step 2/3: Converting to LeRobot v3 ($LEROBOT_DIR) ==="
rm -rf "$LEROBOT_DIR"
EPS=("$CLEAN_DIR"/${EP_GLOB:-20261212*})   # 원본: 20261208* (pa22 수집일)
"$PY" "$CONV" \
  --repo-id local/recycle_v6_ik_1208 \
  --root "$LEROBOT_DIR" \
  --fps 10 \
  --image-size 240x320 \
  --smooth-window 3 \
  --compress-still \
  --mask-axis-json "$CLEAN_DIR/mask_axis.json" \
  "${EPS[@]}"

echo "[$(date '+%F %T')] === Step 3/3: Training ACT real_v6 (50K steps) ==="
systemctl --user stop pickd 2>/dev/null || true
ollama stop qwen3.5:9b 2>/dev/null || true
sleep 2
nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv,noheader || true

rm -rf "$OUT_DIR"
"$TRAIN" \
  --dataset.repo_id=local/recycle_v6_ik_1208 \
  --dataset.root="$LEROBOT_DIR" \
  --dataset.image_transforms.enable=true \
  "--dataset.image_transforms.tfs=$TFS" \
  --policy.type=act \
  --policy.chunk_size=20 \
  --policy.n_action_steps=10 \
  --policy.kl_weight=10.0 \
  --policy.push_to_hub=false \
  --output_dir="$OUT_DIR" \
  --steps=${STEPS:-50000} \
  --batch_size=16 \
  --save_freq=25000 \
  --log_freq=500 \
  --seed=1 \
  >"$LOG_FILE" 2>&1

echo "[$(date '+%F %T')] === Training done! Restarting pickd ==="
systemctl --user start pickd 2>/dev/null || true
echo "[$(date '+%F %T')] === real_v6 pipeline complete ==="
