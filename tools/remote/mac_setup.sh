#!/usr/bin/env bash
# 맥에서 한 번 실행: PC 접속 설정 + ACT 학습 환경(MPS) + lv3-* 명령. 여러 번 실행해도 됨. (tools/remote/README.md)
#   ssh pa27@pa27-Legion-Pro-5-16IAX10.local 'cat ~/PA_lv3_assignment_james/tools/remote/mac_setup.sh' > /tmp/lv3_mac_setup.sh && bash /tmp/lv3_mac_setup.sh
set -euo pipefail
# 모든 출력을 ~/lv3/setup.log 에 남기고, 끝나면(실패해도) PC ~/act_pick_data/mac_setup.log 로 보낸다 → PC 쪽에서 원인 확인
mkdir -p ~/lv3
exec > >(tee ~/lv3/setup.log) 2>&1
STEP="시작"
step() { STEP="$1"; echo; echo "== $1"; }
report() {
  code=$?
  [ $code -eq 0 ] && echo "== 결과: 성공" || echo "== 결과: 실패 (단계: $STEP, 코드 $code)"
  { sw_vers; uname -m; } 2>/dev/null
  sleep 1
  scp -q -o ConnectTimeout=8 ~/lv3/setup.log "pa27@${LV3_PC_HOST:-pa27-Legion-Pro-5-16IAX10.local}:act_pick_data/mac_setup.log" 2>/dev/null \
    || scp -q -o ConnectTimeout=8 ~/lv3/setup.log "pa27@${LV3_PC_IP:-10.2.150.221}:act_pick_data/mac_setup.log" 2>/dev/null \
    && echo "(로그를 PC 로 보냄)"
}
trap report EXIT
PC_HOST="${LV3_PC_HOST:-pa27-Legion-Pro-5-16IAX10.local}"
PC_IP="${LV3_PC_IP:-10.2.150.221}"
REPO=/home/pa27/PA_lv3_assignment_james
step "1/6 ssh 설정"
mkdir -p ~/.ssh ~/lv3/bin ~/lv3/data ~/lv3/outputs ~/lv3/models
touch ~/.ssh/config && chmod 600 ~/.ssh/config
if ! grep -q "^Host lv3-pc$" ~/.ssh/config; then
  cat >> ~/.ssh/config <<EOF

# ---- lv3 리눅스 PC (tools/remote/mac_setup.sh) ----
Host lv3-pc lv3-pc-ip lv3-pc-ts
  User pa27
  ServerAliveInterval 20
  ServerAliveCountMax 3
  ControlMaster auto
  ControlPath ~/.ssh/cm-%r@%h-%p
  ControlPersist 10m
Host lv3-pc
  HostName $PC_HOST
Host lv3-pc-ip
  HostName $PC_IP
Host lv3-pc-ts
  HostName pa27-legion-pro-5-16iax10
EOF
  echo "~/.ssh/config 에 lv3-pc 추가"
fi
step "2/6 PC 접속 확인"
PC=lv3-pc
ssh -o ConnectTimeout=8 $PC true 2>/dev/null || { PC=lv3-pc-ip; ssh -o ConnectTimeout=8 $PC true; }
echo "PC 접속 OK ($PC)"
step "3/6 lv3-* 명령 복사"
rsync -a "$PC:$REPO/tools/remote/mac/" ~/lv3/bin/
chmod +x ~/lv3/bin/lv3-*
grep -q 'lv3/bin' ~/.zshrc 2>/dev/null || echo 'export PATH="$HOME/lv3/bin:$HOME/.local/bin:$PATH"' >> ~/.zshrc
export PATH="$HOME/lv3/bin:$HOME/.local/bin:$PATH"
step "4/6 uv 설치 확인"
command -v uv >/dev/null || curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$PATH"
step "5/6 학습 환경 (lerobot 0.7.0, 몇 분 걸림)"
[ -x ~/lv3/train/.venv/bin/python ] || uv venv --python 3.12 ~/lv3/train/.venv
uv pip install --python ~/lv3/train/.venv/bin/python "lerobot[training,dataset]==0.7.0" rerun-sdk
~/lv3/train/.venv/bin/python - <<'P'
import torch, lerobot, platform
print(f"lerobot {lerobot.__version__}  torch {torch.__version__}  {platform.machine()}  MPS {'사용 가능' if torch.backends.mps.is_available() else '없음 (CPU 학습)'}")
P
step "6/6 마무리"
if command -v code >/dev/null; then code --install-extension ms-vscode-remote.remote-ssh >/dev/null && echo "VS Code Remote-SSH 설치"; fi
sysctl -n machdep.cpu.brand_string hw.memsize | paste - - | awk '{printf "맥: %s, 메모리 %.0f GB\n", $1" "$2" "$3, $NF/1073741824}'
echo "완료. 새 터미널에서: lv3-shell / lv3-pull / lv3-train / lv3-push / lv3-viz (tools/remote/README.md)"
