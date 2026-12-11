# 한 분할 창으로 전부 재시작 (Pi bringup 은 유지). 미션은 걸지 않음
S=$HOME/.cache/lv3_real_manual; cd ~/PA_lv3_assignment_james
PI_IP="$(cat ~/.papimon_ip)"
for n in nav2 detect mission act_handover watch latency; do
  f="$S/$n.sh"
  [ -f "$f" ] || continue
  sed -i -E "s/ROS_STATIC_PEERS=[0-9.]+/ROS_STATIC_PEERS=$PI_IP/g; s/robot_ip:=[0-9.]+/robot_ip:=$PI_IP/g" "$f"
done
rm -f ~/lv3_runs/bin_tags_state.json   # 수거함 태그 기억은 재시작마다 새로
for n in nav2 rviz detect mission act_handover watch pickd; do kill -INT $(cat $S/$n.pid 2>/dev/null) 2>/dev/null; done
# Include a daemon started outside a terminal, whose old PID file may have
# been replaced by a later failed duplicate startup.
pkill -TERM -u "$UID" -f "^python3 -B /home/pa27/PA_lv3_assignment_james/tools/act_pick_pa22/pickd.py$" 2>/dev/null || true
for i in $(seq 20); do pgrep -f "[c]omponent_container|[a]ct_pick_server.py|[p]ickd.py|[r]viz2 -d|lib/[r]ecycle_|[p]ick_handover.py" >/dev/null || break; sleep 1; done
rm -f $S/{nav2,rviz,detect,mission,act_handover,watch,pickd}.pid /tmp/lv3_lens.sock; pkill -TERM -f "[t]erminator -u"; sleep 1
touch $S/scan_done
# 12-11: 미션 파라미터를 매 up 마다 다시 만든다 (go.sh 는 collect 만 불러 12-09 파일을 계속 쓰고 있었다)
C=ros2/mission/recycle_mission/config
python3 tools/manual_grasp/make_params.py -o ~/lv3_runs/mission_papimon.yaml --bins ~/lv3_runs/bins.yaml --overlay $C/mission_real_manual.yaml --overlay $C/mission_real_papimon.yaml || { echo "기동 실패: 미션 파라미터 생성 실패"; exit 1; }
export DISPLAY=:1 XAUTHORITY=/run/user/1000/gdm/Xauthority DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
nohup terminator -u -g $S/core.conf -l core >$S/core.log 2>&1 </dev/null &
sleep 40
echo "위치는 RViz 의 2D Pose Estimate 로 직접 지정 (저장된 옛 위치를 보내지 않음)"
source /opt/ros/lyrical/setup.bash; source ~/lv3_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=$(cat ~/.papimon_ip) FASTDDS_DEFAULT_PROFILES_FILE=$PWD/sim/fastdds/wide_peers.xml
set -o pipefail
timeout 80 python3 tools/real/ready_check.py --require-act --timeout 60 --hold 5 2>&1 | tail -1 | cut -c1-300 || { echo "기동 실패: 준비 검사 미통과. /arm_task home 및 후속 검사를 실행하지 않음"; exit 1; }
if [ "${NOARM:-1}" = 0 ]; then timeout 60 ros2 action send_goal /arm_task recycle_interfaces/action/ArmTask "{task: home}" </dev/null 2>&1 | grep -E "success|status" | tail -2; fi
PICK_ROBOT=papimon timeout 90 bash tools/act_pick_pa22/pick_robot.sh check 2>&1 | grep -E "XX|집기 "
echo "창: $(pgrep -fc '[t]erminator -u -g') · $(tail -1 $S/core.log | cut -c1-80)"
bash ~/lv3_runs/reloc.sh
