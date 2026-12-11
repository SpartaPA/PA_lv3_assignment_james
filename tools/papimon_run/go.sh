#!/bin/bash
# 시작 한 번에: 위치 확인 (지도 벽과 라이다) → bag 기록 → 미션 시작. 로봇이 움직인다 (비상 정지 = OpenCR 전원)
cd ~/PA_lv3_assignment_james
python3 ~/lv3_runs/nav_guard.py check || exit 1
L=$(sed -n 2p ~/.cache/lv3_real_manual/cmd.sh)
bash -c "$L && python3 tools/real/ready_check.py --require-act --timeout 45 --hold 3" || {
  echo "미션 시작 차단: 제어·센서·위치·집기 서버 준비 검사 실패"
  exit 1
}
F=$(find sim -name fastdds_slam.xml | head -1)
M=$(timeout 40 bash -c "source /opt/ros/lyrical/setup.bash; source ~/lv3_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_DEFAULT_PROFILES_FILE=$PWD/$F; python3 ~/lv3_runs/match.py 2>/dev/null" | grep 스캔)
echo "위치: $M"
P=$(echo "$M" | grep -o "5 cm 안 [0-9]*" | grep -o "[0-9]*$")
if [ "${P:-0}" -lt 60 ]; then
  echo "위치 점수 ${P:-?}% < 60% → 저장된 마지막 위치로 자동 지정 (RViz 안 찍어도 됨)"
  timeout 30 bash -c "source /opt/ros/lyrical/setup.bash; source ~/lv3_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_DEFAULT_PROFILES_FILE=$PWD/$F; python3 ~/lv3_runs/set_pose.py"
  M=$(timeout 40 bash -c "source /opt/ros/lyrical/setup.bash; source ~/lv3_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_DEFAULT_PROFILES_FILE=$PWD/$F; python3 ~/lv3_runs/match.py 2>/dev/null" | grep 스캔)
  echo "위치(재확인): $M"
  P=$(echo "$M" | grep -o "5 cm 안 [0-9]*" | grep -o "[0-9]*$")
fi
[ "${P:-0}" -ge 40 ] || { echo "위치가 안 맞음 (5 cm 안 ${P:-?}% < 40%) → 로봇을 시작 위치에 놓았는지 확인"; exit 1; }
mkdir -p ~/lv3_runs/run_bags
pkill -TERM -f "ros2 bag [r]ecord" 2>/dev/null; sleep 1
rm -f ~/lv3_runs/run_bags/.current_recording
nohup bash -c "$L; exec bash tools/real/record_run.sh mission" 9>&- > ~/lv3_runs/run_bags/record.log 2>&1 < /dev/null &
record_wrapper_pid=$!
record_ready=0
for _ in $(seq 1 80); do
  if [ -f ~/lv3_runs/run_bags/.current_recording ]; then
    B="$(cat ~/lv3_runs/run_bags/.current_recording)"
    if [ -f "$B/recording_ready" ]; then
      record_ready=1
      echo "bag 준비 완료: $B"
      break
    fi
  fi
  kill -0 "$record_wrapper_pid" 2>/dev/null || break
  sleep 1
done
[ "$record_ready" = 1 ] || { echo "bag 준비 실패. 미션을 시작하지 않음"; tail -n 30 ~/lv3_runs/run_bags/record.log; exit 1; }
python3 ~/lv3_runs/nav_guard.py check || { kill -TERM "$record_wrapper_pid" 2>/dev/null; exit 1; }
result=$(SKIP_READY=1 bash sim/real_manual.sh collect 2>&1)
status=$?
printf '%s\n' "$result"
if [ "$status" -ne 0 ] || ! grep -Fq 'success=True' <<< "$result"; then
  kill -TERM "$record_wrapper_pid" 2>/dev/null || true
  exit 1
fi
echo "끝나면: bash sim/real_manual.sh stop; 분석: python3 tools/real/idle_report.py \$(ls -td ~/lv3_runs/run_bags/*/ | head -1)"
