#!/usr/bin/env bash
# 호스트에서 ACT·Lens-0 서버를 띄워 둔다 (컨테이너의 act_runner 가 포트 5601·5602 로 붙음 — act_py.sh · lens_py.sh).
# 시뮬레이션 ACT 평가처럼 act_runner 를 여러 번 돌릴 때 (sim/act_data/README.md 5). sim/run.sh --act 는 이것을 쓰지 않고
# 따로 (집을 때만 Lens 를 올리는 --per-client, 포트 SIM_ACT_PORT·SIM_LENS_PORT 기본 5611·5612) 띄운다.
#   sim/act_bridge/start_servers.sh                       # 팀 체크포인트 ($ACT_CKPT)
#   sim/act_bridge/start_servers.sh <pretrained_model 폴더>  # 새로 학습한 체크포인트
#   sim/act_bridge/start_servers.sh stop
# 로그: 이 폴더의 act_serve.log · lens_serve.log (git 에 안 올라감)
set -e
B="$(cd "$(dirname "$0")" && pwd)"
A="$(dirname "$(dirname "$B")")/tools/act_pick"
source "${ACT_ENV:-$HOME/act_pick_env/env.bash}"
pkill -f "tcp_serve.py 560[12] " 2>/dev/null || true
[ "${1:-}" = stop ] && { echo "서버 끔"; exit 0; }
CKPT="${1:-$ACT_CKPT}"
sleep 1
cd "$B"
nohup python3 tcp_serve.py 5601 -- "$ACT_PY" "$A/act_server.py" --ckpt "$CKPT" > act_serve.log 2>&1 &
nohup python3 tcp_serve.py 5602 -- "$LENS_PY" -B "$A/lens_server.py" > lens_serve.log 2>&1 &
echo "ACT 체크포인트: $CKPT"
for _ in $(seq 60); do
  grep -q "tcp_serve 5601\] ready" act_serve.log 2>/dev/null && grep -q "tcp_serve 5602\] ready" lens_serve.log 2>/dev/null \
    && { echo "준비됨"; nvidia-smi --query-gpu=memory.used --format=csv,noheader; exit 0; }
  sleep 5
done
echo "60 s 넘게 준비 안 됨 — $B/act_serve.log, lens_serve.log 확인"; exit 1
