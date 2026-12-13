#!/bin/bash
# 미션 회차 bag 기록 (이미지 없이 가볍게). 시간 낭비 분석: python3 tools/real/idle_report.py <bag 폴더>
#   bash tools/real/record_run.sh [이름]   → ~/lv3_runs/run_bags/<시각>_<이름>/
# 도메인 27 (로봇) 환경에서 실행. /mission/status 는 같은 도메인에 있어야 한다
OUT=$HOME/lv3_runs/run_bags/$(date +%H%M%S)_${1:-run}
mkdir -p "$(dirname "$OUT")"
exec ros2 bag record -s mcap -o "$OUT" --topics /mission/status /odom /joint_states /cmd_vel /safety/cmd_vel_out \
  /arm_controller/joint_trajectory /recycle/objects /tf_mission
