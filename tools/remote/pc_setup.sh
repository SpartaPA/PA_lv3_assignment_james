#!/usr/bin/env bash
# PC(리눅스) 원격 작업 준비: tmux 설정 + `lv3` 명령. 여러 번 실행해도 됨. (tools/remote/README.md)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ ! -f ~/.tmux.conf ]; then
  cat > ~/.tmux.conf <<'T'
# lv3 원격 작업 (tools/remote/pc_setup.sh)
set -g mouse on
set -g history-limit 50000
set -g default-terminal "tmux-256color"
set -g base-index 1
set -g renumber-windows on
set -g status-right "#H  %H:%M"
T
  echo "~/.tmux.conf 만듦"
fi
mkdir -p ~/.local/bin ~/act_pick_data/{lerobot,models,auto,sim}
ln -sf "$HERE/lv3_tmux.sh" ~/.local/bin/lv3
echo "명령 lv3 준비됨 ($(readlink -f ~/.local/bin/lv3))"
