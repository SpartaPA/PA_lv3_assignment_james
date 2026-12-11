# Pi bringup 만 확실히 다시: 이전 것 전부 종료 확인 → 새로 시작 → 새 PID·모터 오류 확인
python3 -c "import pathlib;s=pathlib.Path.home().joinpath(\".cache/lv3_real_manual/pi.sh\").read_text();a=s.index(\"exec ssh -t papimon '\")+len(\"exec ssh -t papimon '\");print(s[a:s.index(\"' )\",a)])" | timeout 20 ssh -o BatchMode=yes papimon "cat > ~/bringup_bg.sh" || exit 1
# 12-11: 로봇 설정 (팔 속도 등) 을 PC 저장소 것으로 맞춘다 — PC·로봇 설정이 갈라지지 않게. Pi 는 --symlink-install 이라 복사만으로 반영
timeout 30 rsync -a ~/PA_lv3_assignment_james/ros2/platform/recycle_bringup/config/ papimon:lv3_ws/PA_lv3_assignment_james/ros2/platform/recycle_bringup/config/ \
  && echo "[$(date +%T)] 로봇 설정 동기화 (recycle_bringup/config)" || { echo "로봇 설정 동기화 실패"; exit 1; }
timeout 40 ssh -n -o BatchMode=yes papimon 'P="[r]os2 launch recycle_bringup|[r]os2_control_node|[r]ealsense2_camera_node|lib/[r]ecycle_|[s]ingle_coin_d4|[r]obot_state_publisher"; pkill -INT -f "[r]os2 launch recycle_bringup"; for i in $(seq 8); do pgrep -f "$P" >/dev/null || break; sleep 1; done; pkill -KILL -f "$P"; sleep 2; pgrep -f "$P" >/dev/null && { echo "이전 bringup 이 안 죽음"; exit 1; }; echo "이전 것 정리 완료"' </dev/null || exit 1
timeout 20 ssh -n -o BatchMode=yes papimon 'setsid nohup bash ~/bringup_bg.sh > ~/bringup_bg.log 2>&1 < /dev/null &' </dev/null
# 12-11: 고정 30 s 대신 상태로 기다림 — 컨트롤러 전부 활성 (spawner 끝) 또는 로봇 설명 대기에 걸림을 보면 바로 다음으로 (최대 60 s)
for _i in $(seq 60); do
  timeout 8 ssh -n -o BatchMode=yes papimon 'grep -aq "Configured and activated all the parsed controllers" ~/bringup_bg.log' && break
  [ "$_i" -ge 20 ] && timeout 8 ssh -n -o BatchMode=yes papimon '[ $(grep -ac "Waiting for data on" ~/bringup_bg.log) -gt 30 ]' && break
  sleep 1
done
echo "[$(date +%T)] Pi bringup 기다림 끝 (${_i} s)"
timeout 20 ssh -n -o BatchMode=yes papimon 'ps -eo lstart,cmd | grep "[r]os2 launch recycle" | cut -c12-19 | sed "s/^/bringup 시작 시각 /"; echo "모터 응답 오류 $(grep -c "no status packet" bringup_bg.log)건, 제어 정지 $(grep -c "Deactivating following hardware" bringup_bg.log)건, 죽은 노드 $(grep -c "process has died" bringup_bg.log)개"; grep -E "torque ON|Successful .activate|Can.t control" bringup_bg.log | cut -c30-140' </dev/null
# 12-11 20:25: controller_manager 가 robot_description 을 못 받아 (Waiting for data on robot_description) 하드웨어가 안 켜진 채
# up 이 끝까지 가서 준비 실패. 30 s 안에 "Successful activate" 가 없으면 bringup 을 한 번 다시 띄운다
if ! timeout 20 ssh -n -o BatchMode=yes papimon "grep -aq \"Successful .activate. of hardware\" ~/bringup_bg.log"; then
  if [ -z "$BU_RETRIED" ]; then
    echo "[$(date +%T)] Pi 하드웨어 활성화 안 됨 ($(timeout 20 ssh -n -o BatchMode=yes papimon "grep -ac \"Waiting for data on\" ~/bringup_bg.log") 번 robot_description 대기) → bringup 한 번 다시"
    BU_RETRIED=1 exec bash "$0"
  fi
  echo "[$(date +%T)] Pi 하드웨어 활성화 실패 (다시 띄워도 안 됨). 로봇 전원·U2D2 확인"
  exit 1
fi
echo "[$(date +%T)] Pi 하드웨어 활성화 확인"
# 12-11 21:18: 하드웨어·컨트롤러는 켜졌는데 PC 에서 /odom·/safety/status 만 안 보임 (Pi 부하로 DDS 연결 일부 누락) → go 준비 실패.
# PC 에서 두 토픽이 실제로 오는지 보고, 안 오면 bringup 을 한 번 다시 띄운다
_E="source /opt/ros/lyrical/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=$(cat ~/.papimon_ip) FASTDDS_DEFAULT_PROFILES_FILE=$HOME/PA_lv3_assignment_james/sim/fastdds/wide_peers.xml"
_miss=$(timeout 30 bash -c "$_E; source ~/lv3_ws/install/setup.bash; python3 ~/PA_lv3_assignment_james/tools/papimon_run/topic_seen.py 20" | tail -1)
[ -z "$_miss" ] && _miss=" (토픽 검사 시간 초과)"
[ "$_miss" = ok ] && _miss=""
if [ -n "$_miss" ]; then
  if [ -z "$BU_RETRIED" ]; then
    echo "[$(date +%T)] PC 에서 안 보이는 로봇 토픽:$_miss → bringup 한 번 다시"
    BU_RETRIED=1 exec bash "$0"
  fi
  echo "[$(date +%T)] PC 에서 안 보이는 로봇 토픽:$_miss (다시 띄워도 안 됨). Wi-Fi·로봇 확인"
  exit 1
fi
echo "[$(date +%T)] PC 에서 로봇 토픽 확인: /odom /safety/status /joint_states /scan"
