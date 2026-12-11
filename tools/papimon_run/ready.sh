#!/bin/bash
# 준비 한 번에: 이전 것 전부 정리 → 로봇 bringup → PC 분할 창 (Nav2·RViz·탐지(ACT v7c)·미션·감시) → 준비 확인·팔 기본자세
# 끝나면 RViz 2D Pose Estimate 로 위치 지정 → bash ~/lv3_runs/go.sh
pkill -TERM -f "record_run.sh mission" 2>/dev/null || true
pkill -TERM -f "ros2 bag [r]ecord" 2>/dev/null
bash ~/lv3_runs/boot.sh
