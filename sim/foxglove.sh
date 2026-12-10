#!/usr/bin/env bash
# 실물 로봇을 Mac 의 Foxglove 로 보기 위한 foxglove_bridge (2026-12-08). 이 노트북(리눅스)에서 실행하고, Mac 은
#   Foxglove → Open connection → Foxglove WebSocket → ws://<이 노트북 IP>:8765 로 붙는다.
#   sim/foxglove.sh          # 로봇 도메인 브리지 (포트 8765): 카메라·관절·/odom·미션 상태 등
#   NAV=1 sim/foxglove.sh    # 노트북 안 Nav2 도메인 브리지도 함께 (포트 8766): /map·costmap·경로
#                            #   (Nav2 는 LOCALHOST 전용 도메인이라 로봇 도메인 브리지로는 안 보임 → 따로 붙인다)
# 처음 한 번: sudo apt install ros-lyrical-foxglove-bridge
# 도메인·로봇 주소·RMW 는 sim/real_manual.sh 와 같은 값 (sim/sim.local.env 의 REAL_DOMAIN_ID, REAL_HOST, REAL_NAV_DOMAIN, REAL_RMW)
# 옵션 (환경변수): PORT=8765, NAV_PORT=8766, BUF=2000000 (send_buffer_limit, 영상이 밀리면 줄임)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(dirname "$HERE")"
source "$HERE/sim.env"
[ -f "$HERE/sim.local.env" ] && source "$HERE/sim.local.env"
: "${REAL_DOMAIN_ID:?sim/sim.local.env 에 REAL_DOMAIN_ID 가 없음}"
REAL_HOST="${REAL_HOST:-pa05.local}"
NAV_DOMAIN="${REAL_NAV_DOMAIN:-31}"
ROS_SETUP="${ROS_SETUP:-$HOME/waffle_mpx/src/tools/lyrical_env.bash}"
PORT="${PORT:-8765}"
NAV_PORT="${NAV_PORT:-8766}"
BUF="${BUF:-2000000}"

set +u; source "$ROS_SETUP"; set -u   # ROS setup 은 정의 안 된 변수를 읽는다
ros2 pkg prefix foxglove_bridge >/dev/null 2>&1 \
  || { echo "foxglove_bridge 가 없음 — sudo apt install ros-lyrical-foxglove-bridge" >&2; exit 1; }
# 우리 메시지(recycle_interfaces)를 Foxglove 가 풀 수 있게
set +u; [ -f "$REPO/install/setup.bash" ] && source "$REPO/install/setup.bash"; set -u

if [[ "$REAL_HOST" =~ ^[0-9]+(\.[0-9]+){3}$ ]]; then PI_IP="$REAL_HOST"
else PI_IP="$(getent hosts "$REAL_HOST" | awk '{print $1; exit}' || true)"; fi
[ -n "$PI_IP" ] || { echo "$REAL_HOST 주소를 못 찾음 — 로봇이 켜져 있고 같은 Wi-Fi 인지 확인" >&2; exit 1; }

bridge() {  # bridge <포트>  (환경은 호출 전에 export)
  exec ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:="$1" -p send_buffer_limit:="$BUF"
}

if [ "${NAV:-0}" = 1 ]; then
  # Nav2 도메인 (sim/real_manual.sh 의 RViz 탭과 같은 환경). 백그라운드로, 이 스크립트가 끝나면 같이 끈다
  ( export ROS_DOMAIN_ID="$NAV_DOMAIN" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= \
      FASTDDS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix recycle_navigation)/share/recycle_navigation/config/fastdds_slam.xml"
    [ "${REAL_RMW:-fastdds}" = cyclonedds ] && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    bridge "$NAV_PORT" ) &
  trap 'kill $! 2>/dev/null || true' EXIT
fi

# 로봇 도메인 (sim/real_manual.sh 의 ENV_RW 와 같은 환경)
export ROS_DOMAIN_ID="$REAL_DOMAIN_ID" ROS_STATIC_PEERS="$PI_IP" \
  FASTDDS_DEFAULT_PROFILES_FILE="$REPO/sim/fastdds/wide_peers.xml"
if [ "${REAL_RMW:-fastdds}" = cyclonedds ]; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="file://$REPO/sim/cyclonedds/static_peers.xml"
fi
IP="$(hostname -I | awk '{print $1}')"
NAV_MSG=""; [ "${NAV:-0}" = 1 ] && NAV_MSG="   Nav2 도메인 $NAV_DOMAIN → ws://$IP:$NAV_PORT"
echo "[foxglove] 로봇 도메인 $ROS_DOMAIN_ID → ws://$IP:$PORT$NAV_MSG"
ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:="$PORT" -p send_buffer_limit:="$BUF"
