#!/usr/bin/env bash
# 실물 pa05 · 수동 집기 수거 연습을 명령 하나로 켜고 끈다 (2026-12-05). 노트북에서 실행.
# VLA 는 팀원이 개발 중이라 집기만 사람이 그리퍼에 쥐여 주고, 나머지(탐색·물체 앞 이동·수거함 이동·놓기·확인)는 미션이 한다.
#   sim/real_manual.sh            # 전부 켜기: 터미널 창 하나에 탭 7 개 (Pi bringup, Nav2, RViz, 탐지, 미션, 쥐여 주기, 명령)
#                                 #   탐지·미션 탭은 전체 스캔이 끝날 때까지 기다린다 (GPU: Ollama 스캔 → Lens-0 순서)
#   sim/real_manual.sh go         # 전체 스캔(팔만 움직여 촬영) → 수거함 좌표 → 미션 파라미터 → 탐지·미션 뜨면 수거 시작
#   sim/real_manual.sh collect    # 수거만 다시 시작
#   sim/real_manual.sh stop       # 미션 정지 (로봇이 멈춤, 노드는 그대로)
#   sim/real_manual.sh down       # 전부 끄기 (각 탭에 Ctrl+C 와 같은 신호, Pi bringup 포함)
# 켠 뒤 할 일: RViz 탭에서 2D Pose Estimate 로 시작 위치 지정 → sim/real_manual.sh go
# 집을 때: 로봇이 물체 앞에 서서 팔을 운반 자세로 올리고 그리퍼를 연다 → handover 탭에 무엇을 쥐여 줄지 뜨면
#          물체를 주워 그리퍼 사이에 넣고 Enter (포기는 n + Enter). 그리퍼가 닫히고 수거함으로 간다
# 옵션 (환경변수): RVIZ=0 (RViz 안 띄움), BAG=0 (bag 기록 안 함, 기본은 ~/recycle_bags 에 기록), SCAN=0 (go 에서 새로 스캔하지 않고 최근 스캔 사용),
#                  CLASSES="carton" (수거할 종류, 기본 "carton, pet, can")
# 도메인·로봇 주소는 sim/sim.local.env (REAL_DOMAIN_ID, REAL_HOST, REAL_NAV_DOMAIN).
# 다른 로봇 (예: papimon) 은 sim.local.env 에 (2026-12-07, 안 주면 pa05 그대로):
#   REAL_WS (노트북 install 이 있는 곳, 기본 저장소), PI_SETUP (Pi 에서 source 할 것), ROBOT_ARGS (Pi robot.launch 인자),
#   REAL_RMW=cyclonedds (Fast DDS 로 서로 못 찾는 로봇), ACT_PICK_CFG (탐지기 설정), MISSION_OVERLAYS (make_params --overlay 들),
#   SCAN_NO_VLM=1 (전체 스캔은 수거함 태그만), ACT_GRASP=1 (집기를 사람 대신 ACT: act_handover 탭), WATCH=0 (감시 탭 끔),
#   TERM_APP=terminator (떠 있는 Terminator 창에 탭으로, 기본 gnome-terminal 새 창)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(dirname "$HERE")"
source "$HERE/sim.env"
[ -f "$HERE/sim.local.env" ] && source "$HERE/sim.local.env"
: "${REAL_DOMAIN_ID:?sim/sim.local.env 에 REAL_DOMAIN_ID 가 없음}"
REAL_HOST="${REAL_HOST:-pa05.local}"
NAV_DOMAIN="${REAL_NAV_DOMAIN:-31}"
PI_SSH="${PI_SSH:-pa05}"                                   # ~/.ssh/config 의 Pi 이름
PI_REPO="${PI_REPO:-git/PA_lv3_assignment_james}"          # Pi 홈 기준 저장소
ROS_SETUP="${ROS_SETUP:-$HOME/waffle_mpx/src/tools/lyrical_env.bash}"
ACT_ENV="${ACT_ENV:-$HOME/act_pick_env/env.bash}"
BINS_YAML="${BINS_YAML:-$HOME/lv3_runs/bins.yaml}"
MISSION_YAML="${MISSION_YAML:-$HOME/lv3_runs/mission_manual.yaml}"   # go 가 만든다 (mission.yaml + 실물 수동 집기 + 수거함)
WS="${REAL_WS:-$REPO}"                                        # 노트북 install/ 이 있는 작업 공간
PI_SETUP="${PI_SETUP:-source $PI_REPO/install/setup.bash}"
ROBOT_ARGS="${ROBOT_ARGS:-scan_yaw:=1.5708 gripper_reversed:=true safety_params:=\$HOME/recycle_cfg/safety_gate_nocollision.yaml manual_grasp:=true camera_profile:=640,480,6}"
ACT_PICK_CFG="${ACT_PICK_CFG:-tools/act_pick/cfg/act_pick_pa05.yaml}"
MISSION_OVERLAYS="${MISSION_OVERLAYS:-}"                      # 비우면 make_params 기본 (mission_real_manual.yaml)
if [ "${REAL_RMW:-fastdds}" = cyclonedds ]; then
  RMW_ENV="RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
  # 고정 피어 주소를 지우지 않고 5 s 마다 탐색 (sim/cyclonedds/static_peers.xml): 첫 탐색 패킷이 Wi-Fi 에서 유실되면
  # 30 s 뒤 Pi 주소를 지워 그 노드만 끝까지 로봇 데이터를 못 받았다 (12-07, 추적 로그로 확인).
  # 로봇 도메인 탭 (ENV_RW) 에만. Nav2·RViz (노트북 안 LOCALHOST) 에 주면 Nav2 노드가 컨테이너에 안 실렸다 (12-07 19:33)
  PEERS_CFG="CYCLONEDDS_URI=file://$REPO/sim/cyclonedds/static_peers.xml"
  PI_DDS="RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://\$HOME/lv3_ws/config/cyclonedds.xml"
else
  RMW_ENV=""
  PEERS_CFG=""
  PI_DDS="FASTDDS_DEFAULT_PROFILES_FILE=\$HOME/.cache/lv3_fastdds_wide_peers.xml"
fi
CLASSES="${CLASSES:-carton, pet, can}"                     # 수거할 종류 (예: CLASSES=can sim/real_manual.sh collect)
STATE="$HOME/.cache/lv3_real_manual"                          # 탭마다 실행 중인 프로세스 PID
mkdir -p "$STATE"

if [[ "$REAL_HOST" =~ ^[0-9]+(\.[0-9]+){3}$ ]]; then PI_IP="$REAL_HOST"   # IP 를 바로 준 경우
else PI_IP="$(getent hosts "$REAL_HOST" | awk '{print $1; exit}' || true)"; fi
[ -n "$PI_IP" ] || { echo "$REAL_HOST 주소를 못 찾음 — 로봇이 켜져 있고 같은 Wi-Fi 인지 확인" >&2; exit 1; }
# 로봇 도메인 환경 (미션·탐지·명령)
ENV_R="source $ROS_SETUP && source $WS/install/setup.bash && export ROS_DOMAIN_ID=$REAL_DOMAIN_ID ROS_STATIC_PEERS=$PI_IP $RMW_ENV"
# 로봇 도메인 노드가 많으면 Fast DDS 고정 주소 연결 한도(기본 4)에 걸려 늦게 뜬 노드가 Pi 의 /odom 을 못 받는다
# → sim/fastdds/wide_peers.xml (한도 32). Nav2 탭은 따로 설정이 있어 ENV_R 그대로
ENV_RW="$ENV_R $PEERS_CFG FASTDDS_DEFAULT_PROFILES_FILE=$REPO/sim/fastdds/wide_peers.xml"
READY_ARGS=""
[ "${ACT_GRASP:-0}" = 1 ] && READY_ARGS="--require-act"

case "${1:-up}" in
  collect)
    bash -c "$ENV_RW && timeout 20 ros2 service list 2>/dev/null | grep -q '^/mission/collect\$'" \
      || { echo "미션이 안 떠 있음 — sim/real_manual.sh 로 켜고 RViz 위치 지정 뒤 sim/real_manual.sh go (detect·mission 탭은 go 전까지 기다림)" >&2; exit 1; }
    # 시작해도 되는 상태 (제어·안전·카메라·탐지기·위치·미션, tools/real/ready_check.py) 가 될 때까지 기다린 뒤 보낸다
    # go.sh 가 방금 같은 검사를 통과했으면 (SKIP_READY=1) 다시 하지 않는다 (12-11: 최대 120 s 를 또 기다렸다)
    [ "${SKIP_READY:-0}" = 1 ] || bash -c "$ENV_RW && python3 $REPO/tools/real/ready_check.py --timeout ${READY_TIMEOUT:-120} $READY_ARGS" || exit 1
    # 12-11 21:30: 시작 요청이 미션 노드에 안 닿고 70 s 넘게 멈춤 → 20 s 안에 답이 없으면 다시 보낸다 (최대 4 번).
    # 첫 요청이 닿고 답만 잃었으면 미션이 이미 실행 중 → run_active 를 보고 성공으로 (미션도 실행 중이면 새 시작을 거절한다)
    for try_ in 1 2 3 4; do
      out=$(bash -c "$ENV_RW && timeout 20 ros2 service call /mission/collect recycle_interfaces/srv/Collect \"{classes: [$CLASSES], instruction: '쓰레기 수거해'}\"" 2>&1)
      if grep -Fq 'success=True' <<< "$out"; then printf '%s\n' "$out"; exit 0; fi
      st=$(bash -c "$ENV_RW && timeout 10 ros2 topic echo --once --field run_active /mission/status" 2>/dev/null | head -1)
      if [ "$st" = "True" ]; then echo "답은 못 받았지만 미션이 이미 실행 중 (run_active True) → success=True"; exit 0; fi
      echo "시작 요청 $try_/4: 답 없음 또는 거절 ($(tail -1 <<< "$out" | cut -c1-120)) → 다시"
    done
    echo "미션 시작 요청 4 번 모두 실패" >&2
    exit 1 ;;
  stop)
    bash -c "$ENV_RW && ros2 service call /mission/stop std_srvs/srv/Trigger"
    exit ;;
  go)
    # 1. 전체 스캔: Ollama(분석)가 GPU 를 쓰므로 Lens-0(탐지)가 뜨기 전에만 한다
    det_pid="$(cat "$STATE/detect.pid" 2>/dev/null || true)"
    if [ "${SCAN:-1}" = 1 ] && [ -n "$det_pid" ] && kill -0 "$det_pid" 2>/dev/null; then
      echo "탐지(Lens-0)가 이미 떠 있어 스캔을 건너뜀 (같이 쓰면 GPU 메모리 부족). 최근 스캔 결과를 씀"
    elif [ "${SCAN:-1}" = 1 ]; then
      bash -c "$ENV_RW && python3 $REPO/tools/real/ready_check.py --camera-only --timeout 8 --hold 1" \
        || { echo "손목 카메라 영상 없음 — 초기 스캔을 시작하지 않음" >&2; exit 1; }
      echo "▶ 전체 스캔 (팔을 위로 뻗고 joint1 만 돌려 촬영 — 팔 주변 비우기)"
      [ -n "$RMW_ENV" ] && export $RMW_ENV   # say_real 의 ros 명령도 같은 RMW 로 (Cyclone 로봇)
      "$HERE/say_real.sh" -y "전체 스캔해" || { echo "전체 스캔 실패 — 위 메시지 확인. 최근 스캔으로 하려면 SCAN=0 sim/real_manual.sh go" >&2; exit 1; }
    fi
    # 2. 최근 스캔 → 수거함 좌표 → 미션 파라미터 한 파일 (mission.yaml + 실물 수동 집기 설정 + 수거함)
    python3 "$REPO/tools/overview_scan/bin_params.py" -o "$BINS_YAML"
    overlay_args=()
    for o in $MISSION_OVERLAYS; do overlay_args+=(--overlay "$o"); done
    if [ "${MISSION_FIXED:-0}" = 1 ]; then echo "미션 설정 고정 파일 사용 (생성 안 함): $MISSION_YAML"; else
      python3 "$REPO/tools/manual_grasp/make_params.py" -o "$MISSION_YAML" --bins "$BINS_YAML" "${overlay_args[@]}"
    fi
    # 3. GPU 비우고 탐지·미션 탭을 깨운다
    ollama stop "${VLM_MODEL:-qwen3.5:4b}" 2>/dev/null || true
    touch "$STATE/scan_done"
    echo "▶ 탐지(Lens-0)·미션이 뜨기를 기다림 (1~2 분)"
    bash -c "$ENV_RW && for i in \$(seq 150); do ros2 service list 2>/dev/null | grep -q '^/mission/collect\$' && exit 0; sleep 2; done; exit 1" \
      || { echo "미션이 5 분 안에 안 뜸 — detect·mission 탭 확인" >&2; exit 1; }
    # 서비스가 떠도 노드가 로봇 데이터를 받기 전일 수 있다 ("/odom 없음" 거절, 12-07) → 준비 상태까지 기다림
    echo "▶ 준비 확인 (제어·안전·카메라·탐지기·위치·미션)"
    bash -c "$ENV_RW && python3 $REPO/tools/real/ready_check.py --timeout ${READY_TIMEOUT:-120} $READY_ARGS" \
      || { echo "준비가 안 돼 수거를 보내지 않음 — 위 항목 확인 뒤 sim/real_manual.sh collect" >&2; exit 1; }
    echo "▶ 수거 시작 ($CLASSES)"
    bash -c "$ENV_RW && ros2 service call /mission/collect recycle_interfaces/srv/Collect \"{classes: [$CLASSES], instruction: '쓰레기 수거해'}\""
    exit ;;
  down)
    # 이 스크립트가 띄운 프로세스만 (PID 파일). 이름으로 찾아 끄지 않는다 — 다른 사람·다른 작업 프로세스 보호
    # Pi 를 끄기 전에 미션 제어를 먼저 멈추고 팔을 시작(휴식) 자세로 접는다 (SKIP_REST=1 로 생략 가능)
    if [ -f "$STATE/mission.pid" ]; then
      mpid="$(cat "$STATE/mission.pid")"
      kill -INT "$mpid" 2>/dev/null && echo "mission 끔 (PID $mpid)"
      rm -f "$STATE/mission.pid"
      sleep 1
    fi
    if [ "${SKIP_REST:-0}" != 1 ]; then
      echo "▶ 팔을 시작 자세(REST)로 접음 (최대 12 s)"
      bash -c "$ENV_RW && timeout 12 python3 $REPO/tools/overview_scan/overview_scan.py rest" || echo "팔 접기 생략 (로봇 응답 없음)"
    fi
    # Pi 먼저: ssh 를 먼저 끊으면 bringup 이 정리 없이 죽을 수 있다
    ssh -o ConnectTimeout=3 "$PI_SSH" 'f=~/.cache/lv3_real_manual_bringup.pid; [ -f $f ] && kill -INT $(cat $f) 2>/dev/null && echo "Pi bringup 끔"; rm -f $f' || true
    sleep 3
    for f in "$STATE"/*.pid; do
      [ -e "$f" ] || continue
      pid="$(cat "$f")"
      kill -INT "$pid" 2>/dev/null && echo "$(basename "$f" .pid) 끔 (PID $pid)"
      rm -f "$f"
    done
    rm -f "$STATE/scan_done"
    exit ;;
  up) ;;
  *) sed -n 2,9p "$0"; exit 2 ;;
esac

# Fast DDS 공유 메모리 정리: 프로세스가 비정상 종료하면 크기 0 인 포트 파일이 남고, 그 포트를 여는 새 노드
# (RViz·Nav2 launch)가 영원히 기다린다 (12-05: RViz 가 안 뜨고 Nav2 노드도 하나도 안 뜸).
# 아무 프로세스도 안 잡은 것만 지운다
bash -c "source $ROS_SETUP >/dev/null 2>&1; timeout 30 fastdds shm clean >/dev/null 2>&1" || true
for f in /dev/shm/fastdds_port*; do
  case "$f" in *_el|*_sl) continue ;; esac   # 잠금 파일은 원래 크기 0
  [ -f "$f" ] && [ ! -s "$f" ] || continue
  if ! ls -l /proc/[0-9]*/fd 2>/dev/null | grep -q "$(basename "$f")\$"; then
    rm -f "$f" "/dev/shm/sem.$(basename "$f")_mutex" && echo "깨진 Fast DDS 포트 파일 지움: $f"
  fi
done

scp -q "$REPO/sim/fastdds/wide_peers.xml" "$PI_SSH:.cache/lv3_fastdds_wide_peers.xml" || echo "주의: Pi 로 Fast DDS 설정 복사 실패" >&2
# 노트북 IP (Pi 가 노트북을 찾을 주소)
LAPTOP_IP="$(ip route get "$PI_IP" | sed -n 's/.* src \([0-9.]*\).*/\1/p')"

# 탭 스크립트: 끝나도 탭이 닫히지 않게 셸로 남는다 (오류를 읽을 수 있게). Ctrl+C 는 실행 중인 명령만 끈다
tab() {  # tab <이름> <환경> <기다릴 조건 설명> <기다릴 셸 조건> <명령>
  local name="$1" env="$2" what="$3" cond="$4" cmd="$5" f="$STATE/$1.sh" wait=""
  [ -n "$cond" ] && wait="echo '기다리는 중: $what'; until $cond; do sleep 2; done"
  cat > "$f" <<EOF
cd $REPO
$env
[ -f $STATE/scan_done ] || [ -z "$what" ] || echo '(detect·mission 은 sim/real_manual.sh go 를 해야 시작함, 기다리는 중 Ctrl+C 로 그만둠)'
$wait
trap true INT   # 여기부터 Ctrl+C 는 실행 중인 명령만 끄고 탭은 셸로 남는다 (기다리는 동안에는 바로 그만둠)
echo '▶ $name 시작'
( echo \$BASHPID > $STATE/$name.pid; exec $cmd )
rm -f $STATE/$name.pid
echo "── $name 끝남 (이 탭은 그대로 셸로 남음) ──"
exec bash
EOF
  echo "$f"
}

SCAN_UP="ros2 topic list 2>/dev/null | grep -q '^/scan\$'"
SCANNED="[ -f $STATE/scan_done ]"   # sim/real_manual.sh go 가 스캔·bins.yaml 을 끝내면 만든다
rm -f "$STATE/scan_done"
ARM_UP="ros2 node list 2>/dev/null | grep -q '/arm_task_server\$'"
OBJ_UP="ros2 topic list 2>/dev/null | grep -q '^/recycle/objects\$'"

T_PI=$(tab pi "" "" "" \
  "ssh -t $PI_SSH '$PI_SETUP && export ROS_DOMAIN_ID=$REAL_DOMAIN_ID ROS_STATIC_PEERS=$LAPTOP_IP $PI_DDS && mkdir -p ~/.cache && echo \$\$ > ~/.cache/lv3_real_manual_bringup.pid && exec ros2 launch recycle_bringup robot.launch.py $ROBOT_ARGS'")
T_NAV=$(tab nav2 "$ENV_R" "Pi 라이다 (/scan)" "$SCAN_UP" \
  "ros2 launch recycle_navigation navigation.launch.py robot_ip:=$PI_IP robot_domain:=$REAL_DOMAIN_ID auto_localize:=false mission_bridge:=true")
# RViz: Nav2 도메인, 노트북 안에서만. NVIDIA 드라이버와 라이브러리 버전이 다르면(재부팅 전) GL 이 안 돼 CPU 로 그린다
P_NAV="\$(ros2 pkg prefix recycle_navigation)/share/recycle_navigation"
T_RVIZ=$(tab rviz "source $ROS_SETUP && source $WS/install/setup.bash && export $RMW_ENV ROS_DOMAIN_ID=$NAV_DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= FASTDDS_DEFAULT_PROFILES_FILE=$P_NAV/config/fastdds_slam.xml QT_SCALE_FACTOR_ROUNDING_POLICY=Floor __GLX_VENDOR_LIBRARY_NAME=mesa LIBGL_ALWAYS_SOFTWARE=1" \
  "" "" "rviz2 -d $P_NAV/config/navigation.rviz")
# 탐지: act_pick_server 의 Lens-0 탐지만 쓴다 (/recycle/objects, 종이팩·페트병·캔 번갈아). /act_pick 은 안 부름.
# Ollama 가 GPU 를 잡고 있으면 Lens-0 가 메모리 부족으로 죽는다 → go 가 먼저 내린다
T_DET=$(tab detect "$ENV_RW && source $ACT_ENV" "전체 스캔 끝 (sim/real_manual.sh go) + Pi 팔 작업 서버" "$SCANNED && $ARM_UP" \
  "python3 tools/act_pick/act_pick_server.py --ros-args --params-file $ACT_PICK_CFG")
T_MIS=$(tab mission "$ENV_RW" "전체 스캔 끝 + 팔 작업 서버 + 탐지 (/recycle/objects)" "$SCANNED && $ARM_UP && $OBJ_UP" \
  "ros2 launch recycle_mission mission.launch.py tf_topic:=/tf_mission params_file:=$MISSION_YAML")
T_HAND=$(tab handover "$ENV_RW" "" "" "python3 tools/manual_grasp/handover.py")
# ACT 집기 (ACT_GRASP=1): /act_pick 성공·실패를 바로 미션에 돌려준다.
# SOLO_PICK=1: 집기를 solo 방식 (~/recycle_solo_ws, real_v6 hybrid) 으로. 같은 요청에 응답기가 둘이면 안 되므로 act_handover 를 대신한다
if [ "${SOLO_PICK:-0}" = 1 ]; then
  T_ACT=$(tab act_handover "$ENV_RW" "" "" "SOLO_ROBOT=papimon bash $HOME/recycle_solo_ws/scripts/act_handover.sh")
else
  T_ACT=$(tab act_handover "$ENV_RW" "" "" "python3 tools/act_pick/act_handover.py")
fi
# 감시 (WATCH=1 기본): 지연 (토픽 나이·끊김·ping, ~/lv3_runs/latency) · 미션 흐름 한 줄 기록 (~/lv3_runs/watch)
T_LAT=$(tab latency "$ENV_RW" "" "" "python3 tools/real/latency_watch.py --pi $PI_SSH")
T_WATCH=$(tab watch "$ENV_RW" "" "" "python3 tools/real/mission_watch.py")
# 기록: 미션이 뜨면 bag 시작 (~/recycle_bags/recycle_<시각>). 로그·탐지 결과·미션/Master 액션·TF·스캔·팔 명령.
# 영상은 뺀다: 노트북 구독자마다 Wi-Fi 로 따로 받아 /odom 이 막힘 (12-05 실물: 카메라 15 fps 를 탐지기가 받는 동안
# 노트북에 /odom·/joint_states 가 안 와 미션이 "/odom 없음" 으로 시작 거부). 카메라도 6 fps 로 낮춤 (탐지는 ≈1 장/s)
# 끝은 sim/real_manual.sh down (Ctrl+C 와 같은 신호라 bag 이 정상으로 닫힘). BAG=0 이면 안 띄움
T_BAG=$(tab bag "$ENV_RW" "전체 스캔 끝 + 팔 작업 서버" "$SCANNED && $ARM_UP" \
  "ros2 launch recycle_bringup record.launch.py images:=false")
cat > "$STATE/cmd.sh" <<EOF
cd $REPO
$ENV_RW
cat <<'TXT'
명령 탭 (로봇 도메인 환경이 잡혀 있음)
  1. RViz 탭에서 2D Pose Estimate 로 시작 위치 지정
  2. sim/real_manual.sh go         # 전체 스캔 → 탐지·미션 시작 → 수거
     sim/real_manual.sh collect    # 수거만 다시
     sim/real_manual.sh stop       # 미션 정지
     sim/real_manual.sh down       # 전부 끄기
TXT
exec bash
EOF

ARGS=(--window --title=pi_bringup -e "bash $T_PI" --tab --title=nav2 -e "bash $T_NAV")
[ "${RVIZ:-1}" = 1 ] && ARGS+=(--tab --title=rviz -e "bash $T_RVIZ")
ARGS+=(--tab --title=detect -e "bash $T_DET" --tab --title=mission -e "bash $T_MIS")
if [ "${ACT_GRASP:-0}" = 1 ]; then
  ARGS+=(--tab --title=act_handover -e "bash $T_ACT")
else
  ARGS+=(--tab --title=handover -e "bash $T_HAND")
fi
[ "${WATCH:-1}" = 1 ] && ARGS+=(--tab --title=watch -e "bash $T_WATCH" --tab --title=latency -e "bash $T_LAT")
[ "${BAG:-1}" = 1 ] && ARGS+=(--tab --title=bag -e "bash $T_BAG")
ARGS+=(--tab --title=command -e "bash $STATE/cmd.sh")
if [ "${TERM_APP:-gnome-terminal}" = terminator ]; then
  # 떠 있는 Terminator 창에 탭으로 (TERM_APP=terminator). 탭 이름 = --title 값
  title=""
  for ((i = 0; i < ${#ARGS[@]}; i++)); do
    case "${ARGS[$i]}" in
      --title=*) title="${ARGS[$i]#--title=}" ;;
      -e) terminator --new-tab -T "$title" -x bash -c "printf '\\033]0;%s\\007' '$title'; ${ARGS[$((i + 1))]}" >/dev/null 2>&1 &
          sleep 0.7; i=$((i + 1)) ;;
    esac
  done
else
  gnome-terminal "${ARGS[@]}" 2>/dev/null
fi
echo "새 터미널 창에 탭을 띄웠습니다 (Pi $PI_IP, 노트북 $LAPTOP_IP, 로봇 도메인 $REAL_DOMAIN_ID, Nav2 도메인 $NAV_DOMAIN)."
echo "RViz 에서 시작 위치를 지정한 뒤: sim/real_manual.sh go   ·   끄기: sim/real_manual.sh down"
