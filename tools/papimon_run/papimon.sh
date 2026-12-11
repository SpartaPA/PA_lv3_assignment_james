#!/bin/bash
# papimon 실물 미션 한 스크립트 (pa27). 터미널 하나에서:
#   bash ~/lv3_runs/papimon.sh up     로봇 켠 뒤: 전부 정리 → Pi bringup → Nav2·RViz·탐지(ACT v7c)·미션·ACT 연결·감시 창 → 준비 확인 → 팔 기본자세
#   (RViz 2D Pose Estimate 로 위치 지정)
#   bash ~/lv3_runs/papimon.sh go     위치 확인 → bag 기록 → 미션 시작 (로봇 움직임, 비상 정지 = OpenCR 전원)
#   bash ~/lv3_runs/papimon.sh stop   미션·bag 멈춤 → 빈손·차체 정지 확인 → 팔 기본자세
#   NOARM=1 bash ~/lv3_runs/papimon.sh stop   팔을 움직이지 않고 종료
#   bash ~/lv3_runs/papimon.sh home   팔 기본자세
#   bash ~/lv3_runs/papimon.sh down   완전 종료 (stop + 팔 기본자세 + Pi bringup 끔 + PC 정리). 다음은 up 부터
cd ~/PA_lv3_assignment_james
if [[ "${1:-}" == up || "${1:-}" == go ]]; then
  exec 9>"$HOME/lv3_runs/.papimon-command.lock"
  flock -n 9 || { echo "다른 up/go 명령이 진행 중입니다." >&2; exit 1; }
fi
env27() { source /opt/ros/lyrical/setup.bash; source ~/lv3_ws/install/setup.bash
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=$(cat ~/.papimon_ip) FASTDDS_DEFAULT_PROFILES_FILE=$PWD/sim/fastdds/wide_peers.xml; }
case "$1" in
  up)   python3 ~/lv3_runs/clean_stale.py
        python3 ~/lv3_runs/nav_guard.py cleanup || exit 1
        bash ~/lv3_runs/ready.sh 9>&- || exit 1
        python3 ~/lv3_runs/nav_guard.py check || exit 1
        python3 ~/lv3_runs/preflight.py ;;   # 준비 점검 (필수): ✗ 가 있으면 go 하지 말 것
  go)   bash ~/lv3_runs/go.sh ;;
  home) (env27; timeout 60 ros2 action send_goal /arm_task recycle_interfaces/action/ArmTask "{task: home}" | grep -E "status") ;;
  stop) stop_result=$(timeout 10 bash sim/real_manual.sh stop 2>&1)
        stop_rc=$?
        printf '%s\n' "$stop_result"
        B="$(cat ~/lv3_runs/run_bags/.current_recording 2>/dev/null || true)"
        [ -n "$B" ] || B="$(ls -td ~/lv3_runs/run_bags/*/ 2>/dev/null | head -1)"
        pkill -TERM -f "ros2 bag [r]ecord" 2>/dev/null || true
        for _ in $(seq 1 15); do
          [ -f "$B/metadata.yaml" ] && break
          sleep 1
        done
        echo "bag: $B"
        if [ -f "$B/metadata.yaml" ]; then
          echo "metadata: ready"
        else
          echo "metadata: missing (bag process did not close cleanly)"
        fi
        python3 ~/lv3_runs/clean_stale.py   # 어제 남은 scan_items 등 잔존 정리 (미션 launch 가 이미 멈춘 뒤)
        home_rc=0
        if [ "$stop_rc" -ne 0 ] || ! grep -Fq 'success=True' <<< "$stop_result"; then
          echo 'HOME 생략: 미션 정지 응답을 확인하지 못했습니다.'
          home_rc=1
        elif [ "${NOARM:-0}" != 1 ]; then
          exec 9>"$HOME/lv3_runs/.papimon-command.lock"
          if flock -n 9; then
            (env27; python3 ~/lv3_runs/home_after_stop.py) || home_rc=1
          else
            echo 'HOME 생략: up/go 명령이 진행 중입니다.'
            home_rc=1
          fi
        fi
        if [ -f "$B/metadata.yaml" ]; then
          (env27; python3 tools/real/idle_report.py "$B" 2>/dev/null) || true
        fi
        python3 ~/lv3_runs/after_run.py || true   # 회차 기록 수집 (제출 문서용): <회차>/evidence/summary.md · results.csv
        exit "$home_rc" ;;
  down) # 완전 종료: 미션·bag 정지 → 팔 기본자세 → Pi bringup (모터·카메라·Gate) 끔 → PC 쪽 전부 정리. 다음 시험은 up 부터
        bash "$0" stop || echo "stop 이 오류로 끝남 — 계속 정리"
        echo "▶ Pi bringup 끔 (모터 토크·카메라·Safety Gate)"
        timeout 40 ssh -n -o BatchMode=yes papimon 'P="[r]os2 launch recycle_bringup|[r]os2_control_node|[r]ealsense2_camera_node|lib/[r]ecycle_|[s]ingle_coin_d4|[r]obot_state_publisher"; pkill -INT -f "[r]os2 launch recycle_bringup"; for i in $(seq 10); do pgrep -f "$P" >/dev/null || break; sleep 1; done; pkill -TERM -f "$P"; sleep 1; pgrep -f "$P" >/dev/null && echo "Pi 프로세스 남음" || echo "Pi bringup 종료 확인"'
        SKIP_REST=1 timeout 60 bash sim/real_manual.sh down 2>&1 | tail -8
        python3 ~/lv3_runs/clean_stale.py
        python3 ~/lv3_runs/nav_guard.py cleanup ;;
  *)    sed -n 2,8p "$0" ;;
esac
