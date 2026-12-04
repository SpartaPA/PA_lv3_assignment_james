#!/usr/bin/env bash
# PC 의 tmux 작업 세션 `lv3` 에 붙는다 (없으면 만든다). 창: sim · robot · data · train · shell
# 각 창은 ROS·act_pick 환경을 읽은 bash 로 시작. 맥에서는 lv3-shell 이 이것을 부른다.
set -euo pipefail
REPO="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
S=lv3
ENVS="source /opt/ros/lyrical/setup.bash; source \$HOME/lv3_ws/install/setup.bash; [ -f \$HOME/act_pick_env/env.bash ] && source \$HOME/act_pick_env/env.bash; cd $REPO"
if ! tmux has-session -t $S 2>/dev/null; then
  tmux new-session -d -s $S -n sim -c "$REPO"
  for w in robot data train shell; do tmux new-window -t $S -n $w -c "$REPO"; done
  for w in sim robot data train shell; do tmux send-keys -t $S:$w "bash --rcfile <(cat ~/.bashrc; echo '$ENVS')" C-m; done
  tmux send-keys -t $S:robot "# 로봇: export ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=<Pi IP> RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" C-m
  tmux send-keys -t $S:sim "# 시뮬: sim/run.sh --no-mission --no-build --no-vlm --scenario act_data" C-m
  tmux select-window -t $S:shell
fi
if [ -n "${TMUX:-}" ]; then tmux switch-client -t $S; else exec tmux attach -t $S; fi
