#!/usr/bin/env bash
# act_pick 추론 환경 설치 (PC, NVIDIA GPU). 2026-12-04
#   bash tools/act_pick/install.sh                 # 기본 PREFIX=~/act_pick_env
#   PREFIX=/data/act_pick_env bash tools/act_pick/install.sh
#   SKIP_WEIGHTS=1 bash tools/act_pick/install.sh  # Lens-0 가중치(8.7 GB) 다운로드 생략
# 끝나면 $PREFIX/env.bash 를 source 하면 act_runner.py 가 이 환경을 씀.
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PREFIX="${PREFIX:-$HOME/act_pick_env}"
PY_VER=3.12
TORCH_INDEX=https://download.pytorch.org/whl/cu128
LENS_GIT=https://github.com/xiaomi-research/xiaomi-lens-0.git
LENS_COMMIT=6d6866c
LENS_HF=xiaomi-research/Xiaomi-Lens-0
ACT_ZIP="${ACT_ZIP:-}"            # 팀 드라이브에서 받은 act_pick_model_030000.zip 경로
ACT_ZIP_SHA256=91e07284799f1b4cd9b65171041dfc9e463af22bb64b1510ec9fb225998258fd
ACT_HF_REPO="${ACT_HF_REPO:-}"      # 예: <계정>/act-pick-recycle-v2 (비공개 → hf auth login 필요)
ACT_HF_REV="${ACT_HF_REV:-main}"

step() { echo; echo "=== $*"; }

step "0. 사전 확인"
command -v uv >/dev/null || { echo "uv 없음: curl -LsSf https://astral.sh/uv/install.sh | sh"; exit 1; }
command -v git >/dev/null || { echo "git 없음"; exit 1; }
nvidia-smi --query-gpu=name,memory.total --format=csv,noheader || { echo "NVIDIA GPU/드라이버 확인 필요"; exit 1; }
for p in python3-opencv ros-lyrical-rosbag2-py; do
  dpkg -s "$p" >/dev/null 2>&1 && echo "ok  $p" || echo "WARN 없음: $p (sudo apt install $p)"
done
command -v ffmpeg >/dev/null && echo "ok  ffmpeg" || echo "WARN ffmpeg 없음 (eval/act_viz_video.py 에만 필요)"
mkdir -p "$PREFIX"

step "1. ACT venv ($PREFIX/act/.venv)"
mkdir -p "$PREFIX/act"
[ -x "$PREFIX/act/.venv/bin/python" ] || uv venv --python "$PY_VER" "$PREFIX/act/.venv"
uv pip install --python "$PREFIX/act/.venv/bin/python" -r "$HERE/requirements_act.txt" \
  --extra-index-url "$TORCH_INDEX" --index-strategy unsafe-best-match

step "2. Lens-0 venv ($PREFIX/lens/.venv)"
mkdir -p "$PREFIX/lens"
[ -x "$PREFIX/lens/.venv/bin/python" ] || uv venv --python "$PY_VER" "$PREFIX/lens/.venv"
uv pip install --python "$PREFIX/lens/.venv/bin/python" -r "$HERE/requirements_lens.txt" \
  --extra-index-url "$TORCH_INDEX" --index-strategy unsafe-best-match

step "2a. Lens-0 퓨전 커널"
if [ "${LENS_FAST:-1}" = 0 ]; then
  echo "건너뜀 (LENS_FAST=0)"
else
  cuda_version="$(LC_ALL=C nvidia-smi | sed -nE 's/.*CUDA Version: ([0-9]+\.[0-9]+).*/\1/p')" || cuda_version=""
  if [[ "$cuda_version" =~ ^([0-9]+)\.([0-9]+)$ ]] &&
      (( 10#${BASH_REMATCH[1]} > 12 ||
         (10#${BASH_REMATCH[1]} == 12 && 10#${BASH_REMATCH[2]} >= 8) )); then
    uv pip install --python "$PREFIX/lens/.venv/bin/python" fla-core==0.6.0
    if (cd "$HERE/wheels" && sha256sum -c SHA256SUMS); then
      uv pip install --python "$PREFIX/lens/.venv/bin/python" \
        "$HERE/wheels/causal_conv1d-1.7.0-cp312-cp312-linux_x86_64.whl"
    else
      echo "WARN causal-conv1d 휠 체크섬 확인 실패. 휠 설치를 건너뜀." >&2
    fi
  else
    echo "WARN 드라이버 CUDA Version 12.8 이상 필요 (현재: ${cuda_version:-unknown}). 퓨전 커널 설치를 건너뜀." >&2
  fi
fi

step "3. Lens-0 코드 ($LENS_GIT @ $LENS_COMMIT)"
[ -d "$PREFIX/lens/xiaomi-lens-0/.git" ] || git clone "$LENS_GIT" "$PREFIX/lens/xiaomi-lens-0"
git -C "$PREFIX/lens/xiaomi-lens-0" checkout -q "$LENS_COMMIT"
uv pip install --python "$PREFIX/lens/.venv/bin/python" -e "$PREFIX/lens/xiaomi-lens-0" --no-deps

step "4. Lens-0 가중치 ($LENS_HF, 약 8.7 GB, bf16 원본)"
if [ "${SKIP_WEIGHTS:-0}" = 1 ]; then
  echo "건너뜀 (SKIP_WEIGHTS=1). 나중에: $PREFIX/lens/.venv/bin/hf download $LENS_HF --local-dir $PREFIX/lens/weights"
else
  "$PREFIX/lens/.venv/bin/hf" download "$LENS_HF" --local-dir "$PREFIX/lens/weights"
fi

step "5. ACT 체크포인트 (팀 드라이브 zip, 또는 HF 저장소)"
if [ -n "$ACT_ZIP" ]; then
  echo "$ACT_ZIP_SHA256  $ACT_ZIP" | sha256sum -c - || { echo "zip 체크섬 불일치 -> 다시 받기"; exit 1; }
  rm -rf "$PREFIX/act/pretrained_model"
  "$PREFIX/act/.venv/bin/python" -c "import zipfile,sys; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$ACT_ZIP" "$PREFIX/act"
  ls "$PREFIX/act/pretrained_model"
elif [ -n "$ACT_HF_REPO" ]; then
  "$PREFIX/lens/.venv/bin/hf" download "$ACT_HF_REPO" --revision "$ACT_HF_REV" --local-dir "$PREFIX/act/pretrained_model"
else
  echo "건너뜀. 드라이브에서 받은 뒤: ACT_ZIP=~/Downloads/act_pick_model_030000.zip bash $0"
fi

step "6. 설치 확인"
"$PREFIX/act/.venv/bin/python" -c "import torch, lerobot; print('ACT ', torch.__version__, 'cuda', torch.cuda.is_available(), 'lerobot', lerobot.__version__)"
"$PREFIX/lens/.venv/bin/python" -c "import torch, transformers, bitsandbytes, xiaomi_lens; print('LENS', torch.__version__, 'cuda', torch.cuda.is_available(), 'transformers', transformers.__version__, 'bnb', bitsandbytes.__version__)"

"$PREFIX/lens/.venv/bin/python" -B -c '
try:
    from transformers.models.qwen3_5 import modeling_qwen3_5 as m
    symbols = {name: getattr(m, name, None) is not None for name in (
        "chunk_gated_delta_rule", "fused_recurrent_gated_delta_rule",
        "causal_conv1d_fn", "causal_conv1d_update",
    )}
except Exception:
    symbols = "unknown"
print(f"LENS_FAST kernels_available={symbols}")
'

cat > "$PREFIX/env.bash" <<EOF
# source $PREFIX/env.bash  -> act_runner.py 가 이 환경을 사용
export ACT_PY=$PREFIX/act/.venv/bin/python
export LENS_ROOT=$PREFIX/lens
export LENS_PY=$PREFIX/lens/.venv/bin/python
export LENS_REPO=$PREFIX/lens/xiaomi-lens-0
export LENS_WEIGHTS=$PREFIX/lens/weights
export LENS_CUDA_GRAPH=1  # 끄려면 unset LENS_CUDA_GRAPH
export ACT_CKPT=$PREFIX/act/pretrained_model
EOF
step "완료. 다음: source $PREFIX/env.bash  (ACT_CKPT 지정됨 → act_runner.py 에서 --ckpt 생략 가능)"
