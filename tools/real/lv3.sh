#!/usr/bin/env bash
# 실물 미션 실행기 (노트북에서 한 명령으로 Pi·노트북 모두). 사용법:
# 저장소 사본 (12-12 인계용). 원본은 각자 ~/lv3.sh 로 복사해 쓴다: cp tools/real/lv3.sh ~/lv3.sh
#   bash ~/lv3.sh solo_setup   # (처음 한 번·solo 코드 바뀔 때) 팀 저장소 solo/ → ~/dockerWorkspace/recycle_solo_ws 복사, 로봇 연결 설정, 빌드
#   bash ~/lv3.sh          # 12-11 기본 = solo 흐름: 창 3 개 (Pi 로봇 구동 · 노트북 Nav2·RViz · 미션). 지시: COMMAND="페트병 수거해줘" bash ~/lv3.sh
#   bash ~/lv3.sh team     # 예전 팀 3 Master 흐름 (Pi pi_all · ACT 집기 · RViz · VLM 명령 창)
#   bash ~/lv3.sh stop     # 로그 모으고 → 전부 끄기 → Pi 남은 노드 확인
#   bash ~/lv3.sh logs     # 로그만 모으기 → ~/lv3_logs/ (runs·pi_ros·laptop·act)
#   bash ~/lv3.sh check    # Pi 에 떠 있는 노드 확인
#   bash ~/lv3.sh bags     # Pi 녹화를 노트북 ~/lv3_logs/bags 로 옮기고 Pi 에서 지움 (stop 이 마지막에 자동으로)
#   bash ~/lv3.sh pano     # 파노라마 촬영 (미션 없이): Pi 로봇만 켜고 팔을 들어 joint1 13 방향 사진 → ~/lv3_logs/pano/<시각>/pano.png
#                          로봇을 경기장 가운데에 두고, 둘레 30 cm 안의 물품을 치운 뒤 실행. 바퀴는 움직이지 않음
#   bash ~/lv3.sh clean    # Pi 에 남은 ROS 노드 강제 정리 (stop 뒤에도 check 에 남아 있을 때)
#   bash ~/lv3.sh pi | nav | act | view | cmd   # 창 하나씩 (view = 카메라 창 + RViz) (이 창에서). nav = 노트북 컨테이너 Nav2 + 위치 자동 찾기
# 시작 자리 (Nav2 초기 자세·위치 자동 찾기 사전 위치): START_X=-0.36 START_Y=0.19 START_YAW=3.124 (지도 좌표, yaw rad) — 12-09 정한 시작 자리
# 환경변수: DOMAIN=55 (로봇 도메인, pa05), ACT=1 (집기를 ACT 로, 0 이면 예전 VLA/수동 경로),
#           REPO (노트북 저장소, 기본 ~/git/RealPJ3/PA_lv3_assignment_james), ACT_CFG (act_pick_server 설정)
DOMAIN="${DOMAIN:-55}"   # pa05 로봇 도메인 (12-12 pa16 노트북). pa3 는 DOMAIN=11 PI=pa3@pa3rpi.local
PI="${PI:-pa05@pa05.local}"
# 서로의 주소를 직접 지정 (ROS_STATIC_PEERS): 자동 탐색만 쓰면 Pi 재부팅 뒤 노트북이 Pi 의 /odom·/scan·/tf 를 못 받았다
# (12-09 15:02 Pi 재부팅 뒤 Nav2 시작 실패·AMCL 위치 없음·RViz 지도 없음. Pi 안에서는 정상, 노트북 컨테이너에서 0 개)
PI_IP="${PI_IP:-$(getent ahostsv4 "${PI#*@}" 2>/dev/null | awk 'NR==1 {print $1}')}"
LAPTOP_IP="${LAPTOP_IP:-$( [ -n "$PI_IP" ] && ip -4 route get "$PI_IP" 2>/dev/null | grep -oP 'src \K\S+')}"
# 고정 시작 자리 (지도 좌표, yaw rad) — Pi Nav2 의 AMCL 이 켤 때 바로 쓴다 (12-09 15:25 실측, 179°)
SX=${START_X:--0.37}; SY=${START_Y:-0.93}; SYAW=${START_YAW:-3.23}   # 12-11 밤: 실물은 지도 +y 를 봄 (수거함이 왼쪽). 3.19 는 라이다 방향(scan_yaw 0) 오류로 나온 값. 시작 자리 (사용자 표시 = 실물 놓는 자리, 미션 벽 맞춤 결과 (-0.34, -0.28, 183°) 와 같음)
RESCAN_X=${RESCAN_X:--1.65}; RESCAN_Y=${RESCAN_Y:-0.05}   # 못 찾으면 가서 다시 스캔하는 자리 (12-11 사용자 표시, 노란색)
NAV_BT="${NAV_BT:-navigate_w_replanning_only_if_path_becomes_invalid.xml}"   # Nav2 복구(회전·대기·후진) 없음: 경로 없으면 바로 실패 (12-11)
ESCAPE_TRIES="${ESCAPE_TRIES:-0}"
TURN_CLEARANCE="${TURN_CLEARANCE:-0.0}"   # 0 = solo '출발 전 벽에서 떼기'(직접 바퀴 명령, costmap 안 봄) 끔 → Nav2·costmap 만 주행 (12-11 오른쪽 벽 충돌)   # 막혀도 미션이 후진·직진으로 빠져나오지 않음 (12-11 다른 로봇 충돌). 넣은 뒤 후진은 그대로
# 수거함 넣을 때 로봇이 보는 지도 방향 (deg). 손으로 주면 그 값 그대로
if [[ $PI == *pa05* ]]; then
  # pa05 경기장은 수거함이 x≈0 쪽 벽 (data/bins.yaml, 12-12 스캔 태그 32 (-0.03, 0.64)) → +x 쪽을 보고 넣음 (solo 기본 0).
  # 180 이면 넣을 자리가 벽 너머라 후보가 전부 탈락했다 (12-12 회차 161431: "수거함 둘레 어느 자리에서도 넣지 못함")
  BIN_APPROACH_DEG=${BIN_APPROACH_DEG:-0.0}
else
  BIN_APPROACH_DEG=${BIN_APPROACH_DEG:-180.0}   # pa3 경기장: 수거함이 지도 왼쪽 벽 (x≈-2.05) → 로봇이 -x 쪽을 보고 넣음
fi
ACT="${ACT:-1}"
REPO="${REPO:-$HOME/git/RealPJ3/PA_lv3_assignment_james}"
[ -d "$REPO" ] || [ ! -d "$HOME/PA_lv3_assignment_james" ] || REPO="$HOME/PA_lv3_assignment_james"   # 저장소를 홈 바로 밑에 받은 노트북
# 로봇별 ACT 설정·영점 표시 파일: pa05 는 관절 영점·그리퍼 방향이 달라 따로 (12-12)
if [[ $PI == *pa05* ]]; then
  ACT_CFG="${ACT_CFG:-$REPO/tools/act_pick/cfg/act_pick_pa05_real_v6.yaml}"
  OFFSET_OK="$HOME/act_models/PA05_JOINT_OFFSET_MEASURED"   # pa05 영점(act_pick_pa05_real_v6.yaml joint_offset)을 다시 확인한 뒤 만드는 표시 파일
else
  ACT_CFG="${ACT_CFG:-$REPO/tools/act_pick/cfg/act_pick_papimon_real_v6.yaml}"   # 팀 설정 그대로
  OFFSET_OK="$HOME/act_models/PA3_JOINT_OFFSET_MEASURED"   # pa3 영점 실측 뒤 만드는 표시 파일 (없으면 ACT 를 띄우지 않음)
fi
ACT_CKPT="${ACT_CKPT:-$HOME/act_models/real_v6_050000/pretrained_model}"   # 팀 설정의 모델 경로(/home/pa27)만 이 노트북 경로로
[ -d "$ACT_CKPT" ] || [ ! -d "$HOME/real_v6_050000/pretrained_model" ] || ACT_CKPT="$HOME/real_v6_050000/pretrained_model"   # 드라이브에서 홈에 받은 노트북
# ACT 서버가 읽는 팀 메시지(recycle_interfaces): 원래 노트북은 ~/lv3_host_ws, 없으면 이 저장소 install
HOST_WS=~/lv3_host_ws/install/setup.bash; [ -f "$HOST_WS" ] || HOST_WS="$REPO/install/setup.bash"
PI_REPO='~/git/PA_lv3_assignment_james'
# ---- solo 미션 (12-11 기본): Pi 는 로봇 구동만, Nav2·미션은 노트북 (~/recycle_solo_ws) ----
# 이 노트북 호스트에는 Nav2 가 없어 solo Nav2·미션은 컨테이너 isaacRosDocker 에서 돈다 (network host → DDS 그대로).
# 작업공간은 호스트·컨테이너가 같이 보는 ~/dockerWorkspace (= 컨테이너 /dockerWorkspace) 에 둔다. Pi 구동 창(ssh)만 호스트
SOLO_WS="${SOLO_WS:-$HOME/dockerWorkspace/recycle_solo_ws}"
SOLO_CWS="/dockerWorkspace/recycle_solo_ws"   # 컨테이너 안 경로
TEAM_WS=$TEAM_WS                            # 컨테이너 안 팀 저장소 작업공간 (recycle_interfaces 등)
# NO_DOCKER=1: 컨테이너 없이 호스트에서 Nav2·미션 (호스트에 ros-lyrical-navigation2 가 깔린 노트북, 12-12 pa16).
# 안 주면 자동: isaacRosDocker 컨테이너가 없고 호스트에 Nav2 가 있으면 1
if [ -z "${NO_DOCKER:-}" ]; then
  NO_DOCKER=0
  if ! docker inspect isaacRosDocker >/dev/null 2>&1 && [ -d /opt/ros/lyrical/share/nav2_bringup ]; then NO_DOCKER=1; fi
fi
if [ "$NO_DOCKER" = 1 ]; then
  SOLO_CWS="$SOLO_WS"
  TEAM_WS="$REPO"
fi
# 호스트 ROS: 원래 노트북은 소스 빌드(~/ros2_lyrical), 없으면 apt 설치본
HOST_ROS=~/ros2_lyrical/install/setup.bash; [ -f "$HOST_ROS" ] || HOST_ROS=/opt/ros/lyrical/setup.bash
# docker exec 대신 쓰는 함수: 컨테이너 모드면 docker exec 그대로, NO_DOCKER 면 옵션(-it, -e)·컨테이너 이름을 떼고 호스트에서 실행
cx() {
  if [ "$NO_DOCKER" != 1 ]; then docker exec "$@"; return; fi
  local kv=()
  while [ $# -gt 0 ]; do
    case "$1" in
      -i|-t|-it) shift ;;
      -e) [[ $2 == *=* ]] && kv+=("$2"); shift 2 ;;   # -e NAME (값 없음) 은 이미 환경에 있음
      isaacRosDocker) shift; break ;;
      *) break ;;
    esac
  done
  env "${kv[@]}" "$@"
}
SOLO_BRANCH="${SOLO_BRANCH:-origin/feat/solo-drop-ik}"   # solo 코드를 가져올 브랜치 (지시·VLM·회차 기록 + 12-12 IK 넣기)
COMMAND="${COMMAND:-}"   # 지시 (예: COMMAND="페트병 수거해줘"). 비우면 solo 기본: 찾은 것 전부, 기록 없음
VLM="${VLM:-1}"          # 1 = 첫 스캔 동안 팀 ACT 서버의 Lens-0 탐지로 대상 판단, 부재·모호면 보류 (지시가 있을 때)
PICK="${PICK:-act}"      # act = 팀 ACT 서버 /act_pick (Lens-0 + ACT, 발제 VLA) · align = 가르친 자세로 집기
ME="$(readlink -f "$0")"
# 창 하나: 화면 출력 전부를 ~/lv3_logs/console/<시각>_<창>.log 에 같이 기록 (script — 화면·입력은 그대로)
CONSOLE=~/lv3_logs/console; mkdir -p "$CONSOLE"
# 노트북 쪽 ACT·사진 저장·명령 창 laptop_all 끄기
local_kill() {
  pkill -INT -f "tools/act_pick/act_handover.py|tools/act_pick/act_pick_server.py|lv3_frames.py" 2>/dev/null
  cx isaacRosDocker pkill -INT -f "ros2 launch recycle_bringup laptop_all.launch.py|ros2 launch recycle_bringup navigation.launch.py|auto_localize" 2>/dev/null
  sleep 3
  cx isaacRosDocker pkill -KILL -f "nav2_container|auto_localize|scan_filter" 2>/dev/null
  sleep 3
  pkill -KILL -f "tools/act_pick/act_handover.py|tools/act_pick/act_pick_server.py|lv3_frames.py|lens_server.py|act_server.py|lv3_camera_view.py|lv3_rviz.rviz" 2>/dev/null
  true
}
win() {
  local log="$CONSOLE/$(date +%Y%m%d-%H%M%S)_$2.log"
  gnome-terminal --title="$1" -- bash -c "script -q -f -c \"DOMAIN=$DOMAIN ACT=$ACT PI_IP=$PI_IP LAPTOP_IP=$LAPTOP_IP REPO='$REPO' ACT_CFG='$ACT_CFG' COMMAND='$COMMAND' VLM=$VLM PICK=$PICK bash '$ME' $2\" '$log'; echo; read -p '끝났습니다. Enter 로 창 닫기'"
}

# 4 분할 창 (QUAD=1, terminator 가 있으면 기본): Pi·ACT 서버·Nav2·명령을 한 창 2×2 로 띄운다 (12-12 사용자).
# 칸마다 _pane 이 정해진 초만큼 기다렸다 시작한다 (예전 창 순서·간격 그대로). stop 이 .stopping 을 만들면
# 끝난 칸은 Enter 없이 닫히고, stop 끝에 창 전체를 닫는다
QUAD_CFG="$CONSOLE/.lv3_terminator"
quad() {   # quad <칸1 이름> <기다릴 초> ... (4 칸: 왼위·오위·왼아래·오아래)
  local v
  for v in DOMAIN ACT PI_IP LAPTOP_IP REPO ACT_CFG COMMAND VLM PICK; do printf 'export %s=%q\n' "$v" "${!v}"; done > "$CONSOLE/.lv3_env"
  rm -f "$CONSOLE/.stopping"
  {
    printf '[global_config]\n  suppress_multiple_term_dialog = True\n[keybindings]\n[profiles]\n  [[default]]\n'
    printf '    scrollback_infinite = True\n    exit_action = close\n    show_titlebar = True\n'
    printf '[layouts]\n  [[lv3]]\n    [[[root]]]\n      type = Window\n      parent = ""\n      size = 1800, 1000\n      title = lv3\n'
    printf '    [[[vp]]]\n      type = VPaned\n      parent = root\n      order = 0\n'
    printf '    [[[top]]]\n      type = HPaned\n      parent = vp\n      order = 0\n'
    printf '    [[[bottom]]]\n      type = HPaned\n      parent = vp\n      order = 1\n'
    local i=0 parent
    while [ $# -ge 2 ]; do
      parent=$([ $i -lt 2 ] && echo top || echo bottom)
      printf '    [[[t%d]]]\n      type = Terminal\n      parent = %s\n      order = %d\n      profile = default\n' "$i" "$parent" $((i % 2))
      printf '      command = bash %s _pane %s %s\n' "$ME" "$1" "$2"
      shift 2; i=$((i + 1))
    done
    printf '[plugins]\n'
  } > "$QUAD_CFG"
  setsid terminator --no-dbus -g "$QUAD_CFG" -l lv3 >/dev/null 2>&1 &
}

# 노트북 녹화 (늘 켬): Nav2 쪽 도메인(local 56)에 Wi-Fi 중계로 들어온 가벼운 토픽만 → Pi 부담 없음 (12-12 사용자:
# Pi 녹화는 Pi 가 못 버팀). 카메라 영상은 뺌. 위치가 틀어지는 원인(odom·IMU·AMCL·라이다)을 다시 재생해 보려는 것
BAG_TOPICS="/odom /imu /scan /tf /tf_static /joint_states /cmd_vel /amcl_pose /plan /initialpose /particle_cloud"
bag_start() {
  # Nav2 와 같은 컨테이너·도메인에서 녹화 (호스트 ROS 는 컨테이너 쪽 데이터를 못 받았다, 12-12 시험). 노트북 ~/dockerWorkspace/lv3_bags
  local out="$SOLO_CWS/../lv3_bags/$(date +%Y%m%d-%H%M%S)"
  cx -d isaacRosDocker bash -c "source /opt/ros/lyrical/setup.bash && \
    export ROS_DOMAIN_ID=${LOCAL_DOMAIN:-56} ROS_STATIC_PEERS= ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      FASTDDS_DEFAULT_PROFILES_FILE=$SOLO_CWS/install/recycle_solo/share/recycle_solo/config/nav/fastdds_udp_only.xml && \
    mkdir -p $SOLO_CWS/../lv3_bags && sleep 20 && exec ros2 bag record -o $out --topics $BAG_TOPICS > /tmp/lv3_bag.log 2>&1" \
    && echo "[lv3] 노트북 녹화 시작 (20 초 뒤): ~/dockerWorkspace/lv3_bags/$(basename "$out")"
}

case "${1:-all}" in
  all|solo)
    # solo 흐름 (#136·#139 실물 성공 구조): Pi 는 팀 bringup 로봇 구동만 (scan_yaw 1.5708·카메라 6 fps, solo robot_up.sh),
    # Nav2·AMCL·RViz 는 노트북 도메인 56 (Wi-Fi 중계 wifi_relay_node), 미션은 노트북 solo mission_node
    [ -f "$SOLO_WS/install/setup.bash" ] || { echo "solo 작업공간이 없음 — 먼저: bash ~/lv3.sh solo_setup"; exit 2; }
    if [ "$NO_DOCKER" != 1 ]; then
      docker start isaacRosDocker >/dev/null || { echo "컨테이너 isaacRosDocker 를 못 켬"; exit 2; }
      bash "$ME" solo_hosts
    fi   # Pi 주소가 바뀌었을 수 있다 (DHCP) → 컨테이너 /etc/hosts 갱신
    if [ "$PICK" = act ] || [ "$VLM" = 1 ]; then
      [ -f "$OFFSET_OK" ] || { echo "관절 영점 실측 표시($OFFSET_OK)가 없음 — ACT 서버를 못 띄움 (PICK=align VLM=0 으로 실행)"; exit 2; }
      NEED_ACT=1
    fi
    ssh -o ConnectTimeout=5 "$PI" true || { echo "Pi ($PI) 에 접속 못 함 — 전원·Wi-Fi 확인"; exit 2; }
    if ssh "$PI" 'pgrep -f "[r]os2 launch|PA_lv3_assignment_james/[i]nstall/|[r]ealsense2_camera" >/dev/null' \
          || cx isaacRosDocker pgrep -f "recycle_solo" >/dev/null 2>&1; then
      echo "앞 실행이 남긴 프로세스 정리 중..."
      bash "$ME" stop >/dev/null 2>&1
    fi
    echo "지시: ${COMMAND:-(없음 — 찾은 것 전부)}  VLM=$VLM  집기=$PICK  출발 ($SX, $SY, $SYAW)"
    if [ "${QUAD:-1}" = 1 ] && command -v terminator >/dev/null; then
      # 한 창 4 분할: 왼위 Pi, 오위 ACT 서버 (15 초 뒤), 왼아래 Nav2 (40 초 뒤), 오아래 명령 (60 초 뒤)
      if [ "${NEED_ACT:-0}" = 1 ]; then quad solo_pi 0 act_server 15 solo_nav 40 solo_cmd 60
      else quad solo_pi 0 idle 0 solo_nav 25 solo_cmd 45; fi
      echo "4 분할 창을 열었습니다 (칸마다 순서대로 시작). RViz 에서 빨간 스캔이 벽과 겹치는지 보고, 아니면 2D Pose Estimate."
      echo "명령은 오른쪽 아래 칸에서. 끌 때: NO_HOME=1 bash ~/lv3.sh stop (창은 알아서 닫힘)"
      exit 0
    fi
    win "Pi 로봇 구동 (solo)" solo_pi
    # 팀 ACT 서버 (호스트, Lens-0 + ACT): 집기(/act_pick)와 VLM 탐지(/recycle/objects) 를 맡는다. Pi 카메라가 뜬 뒤에
    [ "${NEED_ACT:-0}" = 1 ] && { sleep 15; win "ACT·Lens 서버 (노트북)" act_server; }
    echo "Pi 구동 창을 열었습니다. 25 초 뒤 노트북 Nav2 창..."; sleep 25
    win "Nav2·RViz (노트북 solo)" solo_nav
    echo "Nav2 창을 열었습니다. RViz 에서 빨간 스캔이 벽과 겹치는지 보고, 아니면 2D Pose Estimate. 20 초 뒤 미션 창..."; sleep 20
    win "명령 (solo 미션)" solo_cmd
    ;;
  _pane)
    # 4 분할 창의 한 칸: _pane <이름> <기다릴 초>. 로그는 win 과 같은 곳 (~/lv3_logs/console/<시각>_<이름>.log)
    source "$CONSOLE/.lv3_env"
    case "$2" in
      solo_pi) T="Pi 로봇 구동 (solo)" ;; act_server) T="ACT·Lens 서버 (노트북)" ;;
      solo_nav) T="Nav2·RViz (노트북 solo)" ;; solo_cmd) T="명령 (solo 미션)" ;; *) T="(빈 칸)" ;;
    esac
    printf '\033]2;%s\007' "$T"
    if [ "$2" = idle ]; then echo "ACT 서버 안 씀 (PICK=$PICK VLM=$VLM)"; exec bash; fi
    [ "${3:-0}" -gt 0 ] && { echo "$T — ${3} 초 뒤 시작..."; sleep "$3"; }
    [ -f "$CONSOLE/.stopping" ] && exit 0
    script -q -f -c "bash '$ME' $2" "$CONSOLE/$(date +%Y%m%d-%H%M%S)_$2.log"
    [ -f "$CONSOLE/.stopping" ] && exit 0
    echo; read -p '끝났습니다. Enter 로 칸 닫기'
    ;;
  solo_setup)
    # 팀 저장소의 solo/ (SOLO_BRANCH) 를 ~/recycle_solo_ws 로 복사·빌드. pa3 값(scripts/robot.env)·잰 값(data/) 은 있으면 그대로 둔다
    git -C "$REPO" fetch -q origin || exit 1
    T=$(mktemp -d); git -C "$REPO" archive "$SOLO_BRANCH" solo | tar -x -C "$T" || exit 1
    mkdir -p "$SOLO_WS"
    EX=(); [ -f "$SOLO_WS/scripts/robot.env" ] && EX+=(--exclude scripts/robot.env); [ -d "$SOLO_WS/data" ] && EX+=(--exclude data/)
    rsync -a "${EX[@]}" "$T/solo/" "$SOLO_WS/" && rm -rf "$T" && rm -f "$SOLO_WS/COLCON_IGNORE"
    # 지금 PI 와 다른 로봇 설정이면 새로 만든다. 로봇별 장착 값: pa05 = 라이다 1.5708·그리퍼 반전·손목 카메라 실측, 그 외 = Pi 기본값
    if [[ $PI == *pa05* ]]; then R_YAW=1.5708; R_GRIP=true; R_ARGS="wrist_camera_rpy:='0.0279 0.4851 0'"; else R_YAW=; R_GRIP=; R_ARGS=; fi
    if ! grep -q "ROBOT_HOST=${PI#*@}\$" "$SOLO_WS/scripts/robot.env" 2>/dev/null; then
      cat > "$SOLO_WS/scripts/robot.env" <<ENV
# 로봇 연결 (lv3.sh solo_setup 이 만듦). env.bash·robot_up.sh 가 읽는다
ROBOT_DOMAIN_ID=$DOMAIN
ROBOT_HOST=${PI#*@}
PI_SSH=$PI
PI_DRIVER_WS=git/PA_lv3_assignment_james
# 라이다·그리퍼 장착: 빈 값 = 인자를 안 넘겨 Pi 기본값 (pa3). pa05 는 1.5708·true
ROBOT_SCAN_YAW=$R_YAW
ROBOT_GRIPPER_REVERSED=$R_GRIP
# 로봇별 추가 구동 인자 (pa05: 손목 D435 각도 실측. Pi ~/.bashrc 는 ssh 명령에서 안 읽혀 여기서 넘김)
ROBOT_LAUNCH_ARGS="$R_ARGS"
ENV
      echo "${PI#*@} 연결 설정 → $SOLO_WS/scripts/robot.env"
    fi
    # 컨테이너는 mDNS(pa3rpi.local) 를 못 찾음 → 컨테이너 /etc/hosts 에 지금 Pi 주소를 넣는다 (실행 때마다 갱신)
    [ "$NO_DOCKER" = 1 ] || bash "$ME" solo_hosts
    cx isaacRosDocker bash -c "cd $SOLO_CWS && source /opt/ros/lyrical/setup.bash && colcon build --symlink-install" || exit 1
    echo "solo 준비 끝: $SOLO_WS ($SOLO_BRANCH)"
    echo "주의: data/poses.yaml·bins.yaml·targets.yaml 은 pa05 값 — pa3 에서는 teach_node 로 자세를 다시 가르칠 것 (README 1단계)"
    ;;
  act_server)
    # 팀 act_pick_server 만 (act_handover 없이): solo 미션이 /act_pick 으로 부르고, 탐지(/recycle/objects) 는 VLM 판단에 씀
    ck="$ACT_CKPT"; source "$HOST_ROS" && source "$HOST_WS" && source ~/act_pick_env/env.bash || exit 1
    ACT_CKPT="$ck"   # 12-11: env.bash 가 ACT_CKPT 를 옛 모델(환경 7 차원)로 덮어 real_v6(9 차원) 설정과 안 맞아 ACT 즉사
    export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$PI_IP FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    cd "$REPO" || exit 1
    echo "ACT 설정: $ACT_CFG"; echo "ACT 모델: $ACT_CKPT"
    exec python3 tools/act_pick/act_pick_server.py --ros-args --params-file "$ACT_CFG" -p ckpt:="$ACT_CKPT"
    ;;
  bins)
    # 수거함 3 개 다시 재기 (수거함을 옮겼거나 밀렸을 때). 미션 스캔은 아는 수거함 좌표를 안 바꾼다 (keep_known_bins, 12-12).
    # 로봇을 수거함 3 개가 0.5~1.2 m 안에 정면으로 보이는 곳에 두고 실행 (Nav2·Pi 는 떠 있어야 함, 미션은 멈춘 상태).
    # 잰 값은 data/bins.yaml (전 값은 bins.yaml.bak_<시각>), 벽 너머 값인지 화면에 확인 줄을 찍는다
    cp "$SOLO_WS/data/bins.yaml" "$SOLO_WS/data/bins.yaml.bak_$(date +%m%d-%H%M%S)" 2>/dev/null
    cx -it isaacRosDocker bash -c "source $SOLO_CWS/scripts/env.bash && \
      ros2 run recycle_solo arena_scan_node --ros-args -p refresh_bins:=true -p show:=false -p return_to_base:=true"
    echo "----- data/bins.yaml -----"; cat "$SOLO_WS/data/bins.yaml"
    echo "벽 안쪽 면 x: can 0.031 · pet 0.011 · carton -0.029 (이보다 크면 벽 너머 = 잘못 잰 것, 다시 재기)"
    bash "$ME" bin_map
    ;;
  bin_map)
    # data/bins.yaml 의 수거함을 경기장 지도에 그린 data/arena_bins.yaml (tools/real/make_bin_map.py). 수거함을 다시 재면 다음 실행에 반영
    python3 "$REPO/tools/real/make_bin_map.py" --map "$SOLO_WS/install/recycle_solo/share/recycle_solo/config/nav/arena_slam.yaml" \
      --bins "$SOLO_WS/data/bins.yaml" --out "$SOLO_WS/data/arena_bins.yaml" --approach-deg "$BIN_APPROACH_DEG"
    ;;
  solo_hosts)
    H=${PI#*@}
    [ -n "$PI_IP" ] || { echo "Pi 주소 모름 ($H)"; exit 1; }
    cx isaacRosDocker bash -c "grep -v ' $H\$' /etc/hosts > /tmp/hosts.new; echo '$PI_IP $H' >> /tmp/hosts.new; cat /tmp/hosts.new > /etc/hosts" \
      && echo "컨테이너 /etc/hosts: $PI_IP $H"
    ;;
  solo_pi)
    exec "$SOLO_WS/scripts/robot_up.sh"
    ;;
  solo_nav)
    # 노트북(컨테이너) Nav2·AMCL·RViz. 출발 자리 = START_X/Y/YAW (지도 좌표)
    bag_start   # 늘 녹화 (가벼운 토픽만, 노트북)
    # 수거함 지도 (BIN_MAP=1, 기본): Nav2 가 뜬 뒤 map_server 에 수거함을 그린 지도를 올린다 (AMCL·costmap 이 같이 받음).
    # nav.launch.py 는 solo 코드라 지도 경로를 못 바꿔 서비스로 바꾼다. 수거함 앞 위치 점수 74~79 → 개선 목적 (12-12)
    if [ "${BIN_MAP:-1}" = 1 ] && bash "$ME" bin_map; then
      ( source "$HOST_ROS" >/dev/null 2>&1
        export ROS_DOMAIN_ID=${LOCAL_DOMAIN:-56} ROS_STATIC_PEERS= ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
               FASTDDS_DEFAULT_PROFILES_FILE="$SOLO_WS/install/recycle_solo/share/recycle_solo/config/nav/fastdds_udp_only.xml"
        for i in $(seq 40); do
          sleep 3
          if timeout 10 ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: $SOLO_WS/data/arena_bins.yaml}" 2>/dev/null \
               | grep -q "result=0"; then
            echo "[lv3] 수거함 지도를 Nav2 에 올림: $SOLO_WS/data/arena_bins.yaml"; exit 0
          fi
        done
        echo "[lv3] !! 수거함 지도를 Nav2 에 못 올림 — 원래 지도로 주행" ) &
    fi
    cx -it -e DISPLAY="$DISPLAY" isaacRosDocker bash -c "source $SOLO_CWS/scripts/env.bash && \
      ros2 launch recycle_solo nav.launch.py x:=$SX y:=$SY yaw:=$SYAW bt_xml:=$NAV_BT"
    ;;
  solo_cmd)
    # 항상 열려 있는 명령 창: 지시를 칠 때마다 solo 미션을 한 번 돌리고 다시 명령을 기다린다.
    # 빈 줄 = 찾은 것 전부 (지시·기록 없음), q = 창 닫기. 미션 중 Ctrl+C = 그 미션만 멈추고 다시 명령>
    echo "명령 예: 페트병 수거해줘 / 캔 버려줘 / 전부 수거해줘   (q = 끝)"
    trap 'echo; echo "(미션 중단 — 다음 명령을 치세요)"' INT
    while true; do
      read -r -e -p "명령> " C || break
      [ "$C" = q ] && break
      # 빈 줄(Enter 실수)로 지시 없는 예전 전부-수거 미션이 몰래 돌던 일 (12-11 저녁: 옛 창 미션이 벽으로 주행)
      [ -z "${C// }" ] && continue
      if cx isaacRosDocker pgrep -f "lib/recycle_solo/mission_node" >/dev/null 2>&1; then
        echo "이미 다른 미션이 돌고 있음 — 먼저 bash ~/lv3.sh stop"; continue
      fi
      # 화면에서는 FastDDS 공유 메모리 경고(RTPS_TRANSPORT_SHM, UDP 로 대신 통신해 무해)만 뺀다.
      # 빼기 전 전체 출력은 ~/lv3_logs/console/<시각>_solo_cmd_raw.log 에 남긴다 (12-12 사용자)
      COMMAND="$C" bash "$ME" solo_mission 2>&1 | tee -a "$CONSOLE/$(date +%Y%m%d-%H%M%S)_solo_cmd_raw.log" \
        | grep --line-buffered -v "RTPS_TRANSPORT_SHM"
      echo "----- 미션 끝 (회차 기록: ~/dockerWorkspace/recycle_solo_ws/data/runs/) -----"
    done
    ;;
  solo_mission)
    ARGS="-p pick_method:=$PICK -p act_pick_script:=$SOLO_CWS/scripts/act_pick_action.py -p act_fallback:=false \
      -p center_x:=$RESCAN_X -p center_y:=$RESCAN_Y -p rescan_yaw_deg:=${RESCAN_YAW:-0.0} -p bin_approach_deg:=$BIN_APPROACH_DEG -p escape_tries:=$ESCAPE_TRIES -p turn_clearance:=$TURN_CLEARANCE -p align_retry_clearance:=$TURN_CLEARANCE \
      -p scan_sweep_step:=${SCAN_STEP:-30.0} -p drop_near_reach:=${DROP_REACH:-0.33}"   # 12-12: 0.36 에서 넣으니 수거함 앞에 못 미쳐 떨어짐 → 3 cm 더 접근 (차체 앞~수거함 앞벽 약 1 cm)   # 12-11: 0.8 m 앞 '다시 재기'(팔 3 자세) 끔 — Lens 위치 + align 맞춤으로 충분. 켜려면 REFINE_DIST=1.0
    # 재스캔 자리에서 볼 방향 RESCAN_YAW (deg, 기본 0 = 수거함 쪽 +x). 재스캔 자리가 서쪽 벽 0.6 m 앞이라
    # 가는 방향(서쪽)으로 서면 경기장 대부분이 뒤 사각지대였다 (12-12). 지시 회차는 그래도 못 찾으면 180° 돌아 한 번 더 봄
    # 스캔 팔 간격 30° (12-12): 45° 면 그리퍼 손가락에 가려진 물체가 옆 장에서도 시야(±34.5°) 밖이라 끝내 안 보였다
    # (페트병이 기둥 앞에서 손가락에 가림). 30° 면 옆 장 화면 안에 들어옴. 9 장, 45° 보다 약 15 초 더. SCAN_STEP=45 로 되돌림
    # 미션 벽 맞춤도 수거함 지도로 (BIN_MAP=0 이면 원래 지도)
    [ "${BIN_MAP:-1}" = 1 ] && bash "$ME" bin_map >/dev/null && ARGS="$ARGS -p map_yaml:=$SOLO_CWS/data/arena_bins.yaml"
    [ -n "$COMMAND" ] && ARGS="$ARGS -p 'command:=$COMMAND' -p vlm_check:=$([ "$VLM" = 1 ] && echo true || echo false)"
    # 12-11 밤 사용자: 같은 종류가 여럿 보여도 보류하지 말고 진행 (발제 모호 시험 회차만 HOLD_AMBIG=1)
    # 12-11: 지시 회차는 높은 자세만 스캔했었음 (107 s → 약 35 s). 12-12 pa3: 낮은 자세를 안 해 가까운 쓰레기를 못 봄 → 기본 둘 다 (높은 자세만: SCAN_LOW=0)
    [ -n "$COMMAND" ] && [ "${SCAN_LOW:-1}" != 1 ] && ARGS="$ARGS -p scan_poses:=[scan_high]"
    [ -n "$COMMAND" ] && ARGS="$ARGS -p vlm_hold_ambiguous:=$([ "${HOLD_AMBIG:-0}" = 1 ] && echo true || echo false)"
    # 팀 저장소 install (recycle_interfaces: act_pick_action.py·vlm_watch.py) 을 solo 위에 얹는다
    cx -it -e DISPLAY="$DISPLAY" isaacRosDocker bash -c "source $SOLO_CWS/scripts/env.bash && \
      source $TEAM_WS/install/local_setup.bash && ros2 run recycle_solo mission_node --ros-args $ARGS"
    ;;
  team)
    # 예전 팀 3 Master 흐름 (pi_all). 12-11 부터 기본은 solo
    if [ "$ACT" = 1 ] && [ ! -f "$OFFSET_OK" ]; then
      echo "ACT: pa3 관절 영점 실측이 아직 없습니다 ($OFFSET_OK 없음) — ACT 집기를 띄우지 않습니다."
      echo "     실측 뒤 ACT_CFG 의 joint_offset 을 고치고: touch $OFFSET_OK   (ACT 없이 켜려면 ACT=0 bash ~/lv3.sh)"
      exit 2
    fi
    ssh -o ConnectTimeout=5 "$PI" true || { echo "Pi ($PI) 에 접속 못 함 — 전원·Wi-Fi 확인"; exit 2; }
    [ -n "$PI_IP" ] && [ -n "$LAPTOP_IP" ] || { echo "Pi·노트북 주소를 못 구함 (PI_IP=$PI_IP LAPTOP_IP=$LAPTOP_IP)"; exit 2; }
    echo "주소: Pi $PI_IP ↔ 노트북 $LAPTOP_IP (ROS_STATIC_PEERS)"
    # ROS 도우미(daemon) 새로: 낡은 노드 목록이 남아 있으면 떠 있는 것도 "없음" 으로 보였다 (12-09)
    ssh "$PI" 'source /opt/ros/lyrical/setup.bash && ros2 daemon stop' >/dev/null 2>&1
    cx isaacRosDocker bash -c 'source /opt/ros/lyrical/setup.bash && ros2 daemon stop' >/dev/null 2>&1
    (source "$HOST_ROS" && ros2 daemon stop) >/dev/null 2>&1
    # 항상 깨끗한 상태에서 시작: 앞 실행이 남긴 것 (반쯤 죽은 pi_all, 노트북 ACT·사진 저장) 을 먼저 정리한다.
    # 남은 pi_all 을 재사용하면 Nav2 가 이미 꺼져 있어 "AMCL 위치 기다리는 중" 에서 멈췄다 (12-08 21:42·21:45)
    if ssh "$PI" 'pgrep -f "[r]os2 launch|PA_lv3_assignment_james/[i]nstall/|[r]ealsense2_camera" >/dev/null' \
       || pgrep -f "tools/act_pick/act_pick_server.py|tools/act_pick/act_handover.py|lv3_frames.py" >/dev/null; then
      echo "앞 실행이 남긴 프로세스 정리 중 (로그·녹화는 먼저 노트북으로)..."
      bash "$ME" logs >/dev/null 2>&1
      local_kill
      bash "$ME" clean
      bash "$ME" bags
    fi
    win "Pi pi_all" pi
    echo "Pi pi_all 창을 열었습니다. 30 초 뒤 노트북 창을 엽니다..."
    sleep 30
    # Nav2 (지도·AMCL·경로·충돌 감시) 는 노트북 컨테이너에서: Pi 에서는 CPU 가 모자라 라이다가 1 s 넘게 늦고
    # 충돌 감시가 로봇을 세웠다 (12-08 22:46). 미션·Gate·로봇 구동은 Pi 그대로
    # Nav2 는 Pi 의 pi_all 안에서 (12-09 16:12: 노트북 Nav2 는 Wi-Fi 지연으로 방향이 틀어져 벽을 밀었음 → Pi 로 되돌림).
    # 노트북 nav 창은 쓰지 않음 (bash ~/lv3.sh nav 로 따로 띄울 수는 있음)
    [ "$ACT" = 1 ] && win "ACT 집기 (노트북)" act
    win "RViz (노트북)" view
    win "VLM 명령" cmd
    ;;
  pi)
    if [ "$ACT" = 1 ]; then
      # 탐지: Pi region 탐지기는 끈다 (perception:=false). 물품 탐지는 노트북 act_pick_server 의 Lens-0 (VLM) 가 Pi 카메라
      # 영상으로 하고 /recycle/objects 로 낸다. 수거함 태그(bin_tags)는 미션과 같이 뜬다. Pi CPU 를 줄이려고 녹화도 영상 뺌
      # (12-08 20:47: Pi 부하 11~13 → AMCL bond 끊김·Gate 검사 5 s)
      # ACT 집기: 실물 ACT 미션 파라미터 (mission_real_manual + mission_real_papimon, 수거함 좌표 ~/lv3_runs/bins.yaml) +
      # manual_grasp:=true (PICK 때 운반 자세로 기다림 → 노트북 act_handover 가 /act_pick 으로 답함)
      exec ssh -t "$PI" "source /opt/ros/lyrical/setup.bash && source $PI_REPO/install/setup.bash && export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$LAPTOP_IP && cd $PI_REPO && mkdir -p ~/lv3_runs && \
python3 tools/manual_grasp/make_params.py -o ~/lv3_runs/mission_act.yaml \
  --overlay ros2/mission/recycle_mission/config/mission_real_manual.yaml \
  --overlay ros2/mission/recycle_mission/config/mission_real_papimon.yaml \
  \$( [ -f ros2/mission/recycle_mission/config/mission_real_pa3.yaml ] && echo --overlay ros2/mission/recycle_mission/config/mission_real_pa3.yaml ) \
  \$( [ -f ros2/mission/recycle_mission/config/mission_one_cycle.yaml ] && echo --overlay ros2/mission/recycle_mission/config/mission_one_cycle.yaml ) && \
ros2 launch recycle_bringup pi_all.launch.py record:=${LV3_RECORD:-false} record_images:=false perception:=false camera_initial_reset:=true camera_depth:=false manual_grasp:=true \
  amcl_set_initial_pose:=true publish_initial_pose:=false initial_pose:=\"$SX $SY $SYAW\" params_file:=\$HOME/lv3_runs/mission_act.yaml; \
echo 'pi_all 끝남 — 남은 노드 정리'; sleep 3; pkill -f 'PA_lv3_assignment_james/[i]nstall/|[/]opt/ros/lyrical/lib/' ; true"
    fi
    exec ssh -t "$PI" "source /opt/ros/lyrical/setup.bash && source $PI_REPO/install/setup.bash && export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$LAPTOP_IP && ros2 launch recycle_bringup pi_all.launch.py record:=true"
    ;;
  nav)
    # 노트북 isaacRosDocker 컨테이너에서 Nav2 (초기 자세 = 고정 시작 자리). Pi 와 같은 로봇 도메인
    cx -it -e LANG=C.UTF-8 -e LC_ALL=C.UTF-8 -e DOMAIN="$DOMAIN" -e ROS_STATIC_PEERS="$PI_IP" -e START_X -e START_Y -e START_YAW -e TEAM_WS="$TEAM_WS" isaacRosDocker bash -c '
source $TEAM_WS/install/setup.bash
export ROS_DOMAIN_ID=$DOMAIN
SX=${START_X:--0.36}; SY=${START_Y:-0.19}; SYAW=${START_YAW:-3.124}   # 시작 자리 고정 (12-09 15:25 실측, 후보 B, 179°)
# Nav2 시작: 평소 시작 자리를 초기 자세로 먼저 준다 (AMCL active 되자마자, 이미 위치가 있으면 안 보냄).
# 안 주면 전역 costmap 이 map 위치를 60 s 기다리다 Nav2 시작 전체가 실패한다 (12-09 12:36 실물: auto_localize 위치가 51 s 째에
# 와서 "Failed to bring up all requested nodes" → 주행 목표를 받을 Nav2 가 없음)
ros2 launch recycle_bringup navigation.launch.py amcl_set_initial_pose:=true publish_initial_pose:=false \
  initial_pose:="$SX $SY $SYAW" &
NAV=$!
# 위치 자동 찾기(auto_localize)는 쓰지 않음: 경기장이 대칭이라 같은 점수의 후보가 둘이고, 사전 위치는 점수 차 1 cm 안일 때만
# 써서 반대편을 골랐다 (12-09 14:49 실물 제자리 회전, 15:25 스캔으로 재현). 시작 자리가 고정이라 위 초기 자세를 AMCL 이 근처에서 다듬음
LOC=""
trap "kill -INT $NAV 2>/dev/null; wait" EXIT INT TERM
wait $NAV
'
    ;;
  view)
    # 노트북 화면: 카메라 창 (~/lv3_camera_view.py: 원본 + Lens-0 탐지) + RViz (~/lv3_rviz.rviz: 지도·라이다·경로·AMCL 위치)
    source "$HOST_ROS" || exit 1
    export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$PI_IP
    # 노트북 호스트는 UDP 만: 호스트와 컨테이너가 같은 기계라 Fast DDS 가 공유 메모리로 주고받으려 하는데 /dev/shm 이 달라
    # 컨테이너의 /map·TF 가 호스트(RViz)에 안 왔다 (12-09 16:3x 확인: SHM 0 개 → UDPv4 만이면 map·tf 받음)
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    # 카메라 창(lv3_camera_view.py)은 끔 — Wi-Fi 대역 (위 act 와 같은 이유, 12-09). RViz 는 카메라를 받지 않음
    rviz2 -d ~/lv3_rviz.rviz &
    RV=$!
    trap 'kill $RV 2>/dev/null' EXIT INT TERM
    echo "RViz 를 띄웠습니다 (이 창을 닫으면 같이 닫힘). 카메라 영상은 Wi-Fi 부담 때문에 노트북에 띄우지 않음"
    wait
    ;;
  act)
    # 노트북 호스트에서 ACT 집기: act_pick_server (Lens-0 + real_v6 ACT, GPU) + act_handover (미션 PICK 기다림 → /act_pick)
    [ -f "$OFFSET_OK" ] || { echo "관절 영점 실측 전 — ACT 를 띄우지 않습니다 ($OFFSET_OK)"; exit 2; }
    ck="$ACT_CKPT"; source "$HOST_ROS" && source "$HOST_WS" && source ~/act_pick_env/env.bash || exit 1
    ACT_CKPT="$ck"   # 12-11: env.bash 가 ACT_CKPT 를 옛 모델(환경 7 차원)로 덮어 real_v6(9 차원) 설정과 안 맞아 ACT 즉사
    export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$PI_IP
    # 노트북 호스트는 UDP 만: 호스트와 컨테이너가 같은 기계라 Fast DDS 가 공유 메모리로 주고받으려 하는데 /dev/shm 이 달라
    # 컨테이너의 /map·TF 가 호스트(RViz)에 안 왔다 (12-09 16:3x 확인: SHM 0 개 → UDPv4 만이면 map·tf 받음)
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    cd "$REPO" || exit 1
    [ -f "$ACT_CFG" ] || { echo "ACT 설정 없음: $ACT_CFG (git pull 했는지 확인)"; exit 2; }
    echo "ACT 설정: $ACT_CFG"
    echo "ACT 모델: $ACT_CKPT"
    python3 tools/act_pick/act_pick_server.py --ros-args --params-file "$ACT_CFG" -p ckpt:="$ACT_CKPT" &
    SERVER=$!
    # 카메라 사진 저장(lv3_frames.py)은 끔: 노트북에서 카메라를 받는 프로그램마다 영상이 따로 와 Wi-Fi 가 차서
    # 라이다가 1.6 s 늦게 도착, Nav2 충돌 감시가 주행을 멈췄다 (12-09 14:12). 카메라는 ACT 서버 하나만 받는다
    trap 'kill -INT $SERVER 2>/dev/null; wait $SERVER 2>/dev/null' EXIT
    python3 tools/act_pick/act_handover.py
    ;;
  cmd)
    cx -it -e LANG=C.UTF-8 -e LC_ALL=C.UTF-8 -e DOMAIN="$DOMAIN" -e ROS_STATIC_PEERS="$PI_IP" -e ACT="$ACT" -e START_X -e START_Y -e START_YAW -e TEAM_WS="$TEAM_WS" isaacRosDocker bash -c '
source $TEAM_WS/install/setup.bash
export ROS_DOMAIN_ID=$DOMAIN REAL_DOMAIN_ID=$DOMAIN REAL_WS=$TEAM_WS
cd $TEAM_WS/src/PA_lv3_assignment_james || exit 1
mkdir -p ~/lv3_runs
# 준비 기다리기: 카메라 영상·Nav2 (bt_navigator active)·AMCL 위치가 모두 될 때까지 (최대 180 s) 명령 창을 열지 않는다.
# 한 번만 확인하면 카메라 하드웨어 리셋·Nav2 시작이 덜 끝난 순간이라 "안 들어옴·준비 안 됨" 을 잘못 띄웠다 (12-09 14:47)
cam_ok() { timeout 15 ros2 topic echo --once /camera/color/camera_info --field width > /dev/null 2>&1; }
nav_ok() { timeout 15 ros2 service call /bt_navigator/get_state lifecycle_msgs/srv/GetState 2>/dev/null | grep -q "label=.active"; }
pose_ok() { timeout 15 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /amcl_pose > /dev/null 2>&1; }
echo "준비 기다리는 중 (카메라 영상 · Nav2 · 로봇 위치, 최대 180 s)..."
C=0; N=0; L=0; T0=$(date +%s)
while [ $(( $(date +%s) - T0 )) -lt 180 ]; do
  [ $C = 1 ] || { cam_ok && { C=1; echo "  카메라 영상 정상 ($(( $(date +%s) - T0 )) s)"; }; }
  if [ "$ACT" = 1 ]; then
    [ $N = 1 ] || { nav_ok && { N=1; echo "  Nav2 준비됨 ($(( $(date +%s) - T0 )) s)"; }; }
    [ $L = 1 ] || { pose_ok && { L=1; echo "  로봇 위치 잡힘 ($(( $(date +%s) - T0 )) s)"; }; }
  else N=1; L=1; fi
  [ $C$N$L = 111 ] && break
  sleep 2
done
[ $C = 1 ] || echo "!! 카메라 영상이 180 s 동안 안 들어옴 — D435 USB 를 다시 꽂고 bash ~/lv3.sh 로 다시 켜세요."
[ $N = 1 ] || echo "!! Nav2 가 180 s 동안 준비 안 됨 — Nav2 창 로그 확인 뒤 bash ~/lv3.sh 로 다시 켜세요."
[ $L = 1 ] || echo "!! 로봇 위치(AMCL)가 180 s 동안 안 잡힘 — Nav2 창의 auto_localize 줄 확인."
[ $C$N$L = 111 ] && echo "준비 완료 — 명령을 넣으세요."
if [ "$ACT" = 1 ]; then
  echo "ACT 모드: 집기는 노트북 ACT 창이 합니다 (laptop_all 의 VLM·VLA 는 띄우지 않음). 명령 입력 / :상태 / :끝"
else
  ros2 launch recycle_bringup laptop_all.launch.py vla:=false > ~/lv3_runs/laptop_all.log 2>&1 &
  echo "laptop_all 시작 (도메인 $DOMAIN, 로그: 컨테이너 ~/lv3_runs/laptop_all.log). 명령 입력 / :상태 / :끝"
fi
while IFS= read -r -e -p "명령> " t; do
  case "$t" in
    "") ;;
    :끝) break ;;
    :상태) ros2 topic echo --once /mission/status | grep -E "state|task|action|message|run_outcome" ;;
    *)
      # 미션은 시작하자마자 지도 위 차체 위치(map→base_footprint)가 필요하다. AMCL 이 아직 위치를 안 냈으면 기다린다
      # (12-08 20:18: pi_all 40 s 뒤 명령 → "차체 지도 위치를 모름" 으로 0.1 s 만에 끝남)
      # AMCL 위치 확인: /amcl_pose (transient_local) 를 그 QoS 로 받으면 마지막 위치가 바로 온다. 예전 tf2_echo map 확인은
      # 컨테이너에서 TF 를 새로 모으느라 들쭉날쭉해 위치가 있어도 60 s 를 넘긴 적이 있다 (12-09 12:12)
      # Nav2 가 다 떴는지 (bt_navigator active). 시작에 실패했으면 주행 목표를 받을 곳이 없다 (12-09 12:36)
      # 서비스로 직접 묻는다: ros2 lifecycle get 은 컨테이너의 ros2 daemon 노드 목록이 낡으면 떠 있는 Nav2 도 "Node not found" (12-09 13:50)
      if ! timeout 20 ros2 service call /bt_navigator/get_state lifecycle_msgs/srv/GetState 2>/dev/null | grep -q "label=.active"; then
        echo "!! Nav2 가 준비되지 않음 (bt_navigator active 아님) — 명령을 보내지 않았습니다. Nav2 창 로그를 확인하거나 bash ~/lv3.sh 로 다시 켜세요."; continue
      fi
      AMCL_Q="ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /amcl_pose"
      if ! timeout 6 $AMCL_Q > /dev/null 2>&1; then
        echo "지도 위치(AMCL) 기다리는 중 (최대 60 s)..."
        if ! timeout 60 $AMCL_Q > /dev/null 2>&1; then
          echo "AMCL 이 위치를 내지 않음 — 명령을 보내지 않았습니다. 이 창을 닫고 노트북에서 bash ~/lv3.sh 로 처음부터 다시 켜세요 (남은 것은 자동 정리)."; continue
        fi
        echo "지도 위치 확인됨"
      fi
      sim/say_real.sh -y "$t" ;;
  esac
done
pkill -INT -f "ros2 launch recycle_bringup laptop_all.launch.py"
'
    ;;
  check)
    exec ssh "$PI" 'pgrep -af "[r]ealsense|[r]os2 launch|[r]os2_control" || echo "Pi: 남은 노드 없음"'
    ;;
  stop)
    touch "$CONSOLE/.stopping"   # 4 분할 칸이 끝나면 Enter 없이 닫히게
    cx isaacRosDocker pkill -INT -f "ros2 bag record -o" 2>/dev/null && echo "노트북: 녹화 끝냄 (~/dockerWorkspace/lv3_bags)" && sleep 2 || true
    bash "$ME" logs
    # solo: 노트북 미션·Nav2 먼저, 그다음 Pi 로봇 구동
    cx isaacRosDocker pkill -INT -f "lib/recycle_solo/mission_node" 2>/dev/null && echo "노트북: solo 미션 종료 신호" || true
    sleep 2
    # 12-11 사용자: stop = 멈추고 시작점(홈)으로 복귀한 뒤 끔. Nav2 가 떠 있을 때만 (NO_HOME=1 이면 바로 끔, 최대 90 초)
    if [ "${NO_HOME:-0}" != 1 ] && cx isaacRosDocker pgrep -f "ros2 launch recycle_solo nav.launch.py" >/dev/null 2>&1; then
      echo "노트북: 시작점 ($SX, $SY) 으로 복귀 중 (최대 90 초, 위험하면 로봇을 드세요)"
      NO_DOCKER=$NO_DOCKER timeout -s INT 90 bash "$ME" cx isaacRosDocker bash -c "source $SOLO_CWS/scripts/env.bash && \
        source $TEAM_WS/install/local_setup.bash && ros2 run recycle_solo mission_node --ros-args \
        -p go_home:=true -p home_x:=$SX -p home_y:=$SY -p home_yaw:=$SYAW" 2>&1 | grep -v "RTPS_TRANSPORT_SHM\|logging was" \
        || echo "노트북: 복귀 실패·시간 초과 — 그대로 끔"
      cx isaacRosDocker pkill -INT -f "lib/recycle_solo/mission_node" 2>/dev/null || true
    fi
    # 12-13: 끝난 mission_node 가 남아 다음 명령을 막던 일 → 남은 것은 강제로 끈다
    sleep 2; cx isaacRosDocker pkill -KILL -f "lib/recycle_solo/mission_node" 2>/dev/null && echo "노트북: 남은 solo 미션 강제 종료" || true
    cx isaacRosDocker pkill -INT -f "ros2 launch recycle_solo nav.launch.py" 2>/dev/null && echo "노트북: solo Nav2 종료 신호" || true
    ssh "$PI" 'pkill -INT -f "ros2 launch recycle_bringup robot.launch.py" && echo "Pi: 로봇 구동 종료 신호" || true'
    ssh "$PI" 'pkill -INT -f "recycle_bringup record.launch.py" && echo "Pi: bag 녹화 종료 신호" || true'
    ssh "$PI" 'pkill -INT -f "ros2 launch recycle_bringup pi_all" && echo "Pi: pi_all 에 종료 신호 보냄 (완전히 꺼질 때까지 10~20 초)" || echo "Pi: pi_all 없음"'
    cx isaacRosDocker pkill -INT -f "ros2 launch recycle_bringup laptop_all.launch.py|auto_localize" 2>/dev/null && echo "노트북: laptop_all 종료 신호 보냄" || true
    local_kill; echo "노트북: ACT 집기·사진 저장 정리"
    pkill -f "lv3.sh' solo_cmd" 2>/dev/null && echo "노트북: 옛 명령 창 닫음" || true
    # 12-13: 강제로 끈 노드가 남긴 Fast DDS 공유 메모리 잠금 때문에 다음 노드가 시작하다 멈췄다 → ROS 가 다 꺼진 뒤 지운다
    sleep 3; cx isaacRosDocker pgrep -f "lib/recycle_solo|nav2|component_container" >/dev/null 2>&1 || cx isaacRosDocker find /dev/shm -name "*fastdds*" -delete 2>/dev/null || true
    echo "20 초 뒤 남은 노드 확인..."; sleep 20
    # Ctrl+C 신호에 안 꺼진 pi_all (노드는 죽고 launch 만 남은 경우 포함) 은 강제로 끈다.
    # 남아 있으면 다음 bash ~/lv3.sh 가 "이미 떠 있음" 으로 보고 죽은 스택을 다시 써서 시작조차 못 했다 (12-08 21:42)
    if ssh "$PI" 'pgrep -f "[r]os2 launch recycle_bringup pi_all" >/dev/null'; then
      echo "Pi: pi_all 이 안 꺼짐 → 강제 정리"; bash "$ME" clean
    fi
    bash "$ME" check
    bash "$ME" bags
    pkill -f "terminator --no-dbus -g $QUAD_CFG" 2>/dev/null && echo "노트북: 4 분할 창 닫음" || true
    bash "$ME" shm_clean
    ;;
  shm_clean)
    # 노트북 FastDDS 공유메모리(/dev/shm) 정리. 노드를 강제로 끄면 통신 포트 파일이 반쯤 만든 채(0 바이트) 남고,
    # 그 뒤 켜는 노드가 그 포트를 열다가 영원히 멈춘다 (12-12 22:39~23:00: 미션이 첫 줄도 못 찍고 Ctrl+C 도 안 먹음,
    # Pi·OpenCR 을 다시 켜도 그대로 — 원인은 0 바이트 fastdds_port7012). stop 이 끝에 부른다.
    # Ctrl+C 에 안 꺼진 미션이 그 포트를 잡고 있으면 정리가 안 되므로 먼저 강제로 끈다
    pkill -9 -f "lib/recycle_solo/mission_node" 2>/dev/null && echo "노트북: 안 꺼진 미션 강제 종료" || true
    ( source /opt/ros/lyrical/setup.bash 2>/dev/null; fastdds shm clean 2>/dev/null | grep -E "cleaned" ) || true
    # fastdds shm clean 이 못 지우는 0 바이트 포트: 아무 프로세스도 안 열고 있을 때만 지운다
    for f in /dev/shm/fastdds_port[0-9]*; do
      case "$f" in *_el|*_sl) continue;; esac
      [ -f "$f" ] && [ ! -s "$f" ] || continue
      if ! ls -l /proc/[0-9]*/fd 2>/dev/null | grep -q " $f\$"; then
        rm -f "$f" "${f}_el" "${f}_sl" "/dev/shm/sem.$(basename "$f")_mutex" && echo "노트북: 깨진 통신 포트 정리 $(basename "$f")"
      fi
    done
    ;;
  bags)
    # Pi 녹화(~/recycle_bags)를 노트북 ~/lv3_logs/bags 로 옮긴다: 복사가 끝난 파일만 Pi 에서 지움 (rsync --remove-source-files).
    # 녹화 중이면 건드리지 않음 (Pi 저장공간 15 GB — 12-08 녹화가 쌓여 빌드가 "No space left on device" 로 실패)
    if ssh "$PI" 'pgrep -f "[r]os2 bag record" >/dev/null'; then
      echo "Pi 에서 녹화 중 — 녹화 파일은 옮기지 않음 (bash ~/lv3.sh stop 뒤 다시)"; exit 0
    fi
    mkdir -p ~/lv3_logs/bags
    if rsync -a --remove-source-files "$PI:recycle_bags/" ~/lv3_logs/bags/; then
      ssh "$PI" 'find ~/recycle_bags -mindepth 1 -type d -empty -delete; df -h / | tail -1 | awk "{print \"Pi 남은 공간 \" \$4}"'
      echo "녹화 → ~/lv3_logs/bags/ (Pi 에서는 지움)"
    else
      echo "녹화 옮기기 실패 — Pi 파일은 그대로 둠"
    fi
    ;;
  logs)
    # 로그 모으기: ~/lv3_logs/ (runs: Pi 회차 jsonl · pi_ros: Pi ROS 로그 · laptop: 컨테이너 명령 해석 · act: 노트북 ACT 기록)
    LOG=~/lv3_logs; mkdir -p "$LOG/runs" "$LOG/pi_ros" "$LOG/laptop" "$LOG/act"
    rsync -a "$PI:lv3_runs/" "$LOG/runs/" 2>/dev/null && echo "Pi 회차 기록 → $LOG/runs/" || echo "Pi 회차 기록 복사 실패"
    d=$(ssh "$PI" 'readlink -f ~/.ros/log/latest' 2>/dev/null)
    [ -n "$d" ] && rsync -a "$PI:$d/" "$LOG/pi_ros/$(basename "$d")/" 2>/dev/null && echo "Pi ROS 로그 → $LOG/pi_ros/$(basename "$d")/"
    { [ "$NO_DOCKER" = 1 ] || docker cp isaacRosDocker:/root/lv3_runs/. "$LOG/laptop/" 2>/dev/null; } && echo "노트북 명령 기록 → $LOG/laptop/"
    [ -d ~/lv3_runs/act_handover ] && rsync -a ~/lv3_runs/act_handover "$LOG/act/" && echo "ACT 집기 기록 → $LOG/act/"
    [ -d "$REPO/tools/act_pick/act_runs" ] && rsync -a "$REPO/tools/act_pick/act_runs/" "$LOG/act/server/" 2>/dev/null
    [ -d "$SOLO_WS/data/runs" ] && rsync -a "$SOLO_WS/data/runs/" "$LOG/solo_runs/" && echo "solo 회차 기록 → $LOG/solo_runs/"
    [ -d "$SOLO_WS/data/debug" ] && rsync -a "$SOLO_WS/data/debug/" "$LOG/solo_debug/" 2>/dev/null
    ;;
  pano)
    # 파노라마 촬영 (시뮬레이션 배경·실물 비교용). 바퀴는 안 움직임: 실측 둘러보기 자세 (overview_scan SCAN_Q234) 로 팔을 들고
    # joint1 만 ±153° 13 방향 (640×480 수평 시야 약 56° → 360° 다 덮음) → 팔 원래 자세로 → 로봇 끄기 → 노트북에서 이어 붙이기
    T=$(date +%Y%m%d-%H%M%S); OUT=~/lv3_logs/pano/$T; mkdir -p "$OUT"
    ssh -o ConnectTimeout=5 "$PI" true || { echo "Pi ssh 안 됨 ($PI)"; exit 1; }
    if ssh "$PI" 'pgrep -f "[r]os2 launch" >/dev/null'; then
      echo "Pi 에 ROS 가 떠 있음 — 먼저 bash ~/lv3.sh stop"; exit 1
    fi
    ANGLES=$(python3 -c "import numpy as n;print(','.join('%.4f'%a for a in n.linspace(-2.67,2.67,13)))" 2>/dev/null \
      || python3 -c "print(','.join('%.4f'%(-2.67+i*5.34/12) for i in range(13)))")
    echo "[pano] Pi 로봇 켜기 (카메라 컬러만) → 팔 들고 13 장 → 끄기. 2~3 분. 결과: $OUT"
    ssh -t "$PI" "source /opt/ros/lyrical/setup.bash && source $PI_REPO/install/setup.bash && export ROS_DOMAIN_ID=$DOMAIN && cd $PI_REPO && \
D=~/lv3_runs/pano/$T && mkdir -p \$D && echo '{\"x\": 0.0, \"y\": 0.0, \"yaw\": 0.0}' > \$D/pose.json && \
(setsid ros2 launch recycle_bringup robot.launch.py camera_initial_reset:=true camera_depth:=false > \$D/robot.log 2>&1 & echo \$! > \$D/launch.pid) && \
trap 'G=\$(cat \$D/launch.pid); kill -TERM -- -\$G 2>/dev/null; for i in \$(seq 20); do kill -0 -- -\$G 2>/dev/null || break; sleep 1; done; kill -KILL -- -\$G 2>/dev/null; echo "[pano] 로봇 끔"' EXIT && \
for i in \$(seq 60); do timeout 5 ros2 topic echo /camera/color/camera_info sensor_msgs/msg/CameraInfo --once >/dev/null 2>&1 && break; sleep 2; done && \
echo '[pano] 로봇·카메라 준비 — 촬영 시작' && \
python3 tools/overview_scan/overview_scan.py capture --dir \$D --angles=$ANGLES --settle 1.0 --depth-topic /pano_no_depth; \
echo \"[pano] 촬영 끝 (종료 코드 \$?)\""
    rsync -a "$PI:lv3_runs/pano/$T/" "$OUT/" || { echo "가져오기 실패"; exit 1; }
    ls "$OUT"/shot*.jpg >/dev/null 2>&1 || { echo "사진이 없음 — $OUT/robot.log 확인"; exit 1; }
    # 이어 붙이기는 컨테이너 (노트북 호스트에 OpenCV 없음)
    tar -C "$REPO" -c tools/panorama | cx -i isaacRosDocker bash -c 'rm -rf /tmp/lv3_pano && mkdir -p /tmp/lv3_pano/in && tar -x -C /tmp/lv3_pano'
    tar -C "$OUT" -c . | cx -i isaacRosDocker tar -x -C /tmp/lv3_pano/in
    cx isaacRosDocker bash -c 'cd /tmp/lv3_pano && python3 tools/panorama/stitch.py in -o in/pano.png --coverage in/pano_coverage.png' \
      && cx isaacRosDocker tar -C /tmp/lv3_pano/in -c pano.png pano_coverage.png | tar -x -C "$OUT"
    echo "[pano] 결과: $OUT/pano.png"
    ;;
  clean)
    # INT → TERM → KILL 순서 (Ctrl+C 를 무시하고 남는 launch·컨테이너가 있었다)
    ssh "$PI" 'P="[r]os2 launch|[/]opt/ros/lyrical/lib/|PA_lv3_assignment_james/[i]nstall/|[r]os2 bag record"
      pkill -INT -f "$P"; sleep 5; pkill -TERM -f "$P"; sleep 3; pkill -KILL -f "$P"; sleep 1
      if pgrep -af "$P" > /tmp/lv3_left; then cut -c1-100 /tmp/lv3_left; else echo "Pi: 정리 완료"; fi'
    ;;
  cx)
    shift; cx "$@" ;;   # timeout 같은 바깥 명령에서 cx 를 부를 때
  *)
    sed -n '2,10p' "$ME"; exit 2 ;;
esac
