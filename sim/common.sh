# sim 스크립트 공통 (source 해서 쓴다): 설정 읽기, 실행 방식, 경로, ROS 명령 실행.
#
# 실행 방식 (sim/sim.env 의 ROS_MODE · ISAAC_MODE)
#   native    ROS 2 Lyrical 과 Isaac Sim 을 이 PC 에 직접 설치 (팀 기본, docker 불필요)
#   container 이미 있는 docker 컨테이너 사용 (작성자 PC)
#   image     docker 이미지로 컨테이너를 만들어 사용
# ROS_MODE 와 ISAAC_MODE 는 둘 다 native 이거나 둘 다 docker 계열이어야 한다.

SIM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname "$SIM_DIR")"
# 명령줄에서 준 값이 sim.env 보다 우선 (예: VLM_MODEL=qwen3-vl:8b sim/console.sh, TRUTH_HZ=10 sim/run.sh)
_CALLER_VLM_MODEL="${VLM_MODEL:-}"
_CALLER_SAY_MODEL="${SAY_MODEL:-}"
_CALLER_TRUTH_HZ="${TRUTH_HZ:-}"
source "$SIM_DIR/sim.env"
[ -f "$SIM_DIR/sim.local.env" ] && source "$SIM_DIR/sim.local.env"
if [ "$ROS_MODE" != native ] && [ -f "$REPO_ROOT/docker/docker.env" ]; then  # 작성자 PC docker 설정
  source "$REPO_ROOT/docker/docker.env"
  [ -f "$SIM_DIR/sim.local.env" ] && source "$SIM_DIR/sim.local.env"   # 개인 값이 우선
fi
[ -n "$_CALLER_VLM_MODEL" ] && VLM_MODEL="$_CALLER_VLM_MODEL"
[ -n "$_CALLER_SAY_MODEL" ] && SAY_MODEL="$_CALLER_SAY_MODEL"
SAY_MODEL="${SAY_MODEL:-$VLM_MODEL}"   # 명령 해석 모델 (비우면 VLM_MODEL)
[ -n "$_CALLER_TRUTH_HZ" ] && TRUTH_HZ="$_CALLER_TRUTH_HZ"
export VLM_MODEL SAY_MODEL OLLAMA_URL SIM_DOMAIN_ID

if [ "$ROS_MODE" = native ] || [ "$ISAAC_MODE" = native ]; then
  [ "$ROS_MODE" = native ] && [ "$ISAAC_MODE" = native ] \
    || { echo "sim.env: ROS_MODE 와 ISAAC_MODE 는 둘 다 native 이거나 둘 다 docker 계열이어야 합니다" >&2; return 2 2>/dev/null || exit 2; }
  SIM_MODE=native
  SIM_WORK="${SIM_WORK:-/tmp/lv3sim-$(id -un)}"   # 실행 중 로그·생성 파일 (끝나면 sim/runs/ 로 복사)
  ROS_WORK="$SIM_WORK/ros"
  ISAAC_WORK="$SIM_WORK/isaac"
  ROS_WS="$LV3_WS"
  ROS_ASSETS="$P3_ASSETS"
else
  SIM_MODE=docker
  USER_TAG="$(id -un)"
  ROSC="$ROS_CONTAINER"; [ "$ROS_MODE" = image ] && ROSC="lv3-ros-$USER_TAG"
  ISAAC="$ISAAC_CONTAINER"; [ "$ISAAC_MODE" = image ] && ISAAC="lv3-isaac-$USER_TAG"
  ROS_WORK=/root/lv3sim
  ISAAC_WORK=/tmp/lv3sim
  ROS_WS="${CONTAINER_WS:-/root/lv3_ws}"  # 컨테이너 안 워크스페이스
  ROS_ASSETS=/root/lv3sim/assets
fi
ENV_ROS="export ROS_DOMAIN_ID=$SIM_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST P3_ASSETS=$ROS_ASSETS; \
source $ROS_WS/install/setup.bash"
# 실물 로봇 (sim/say_real.sh 가 REAL_ROBOT=1 로 부름): 시뮬레이션 도메인·LOCALHOST 대신 로봇 도메인으로.
#   sim/sim.local.env 에 개인 값: REAL_DOMAIN_ID (필수, 로봇 bringup 과 같게 — 남의 로봇에 명령하지 않도록 기본값 없음),
#   REAL_HOST (예: pa05.local, Wi-Fi 에서 자동 탐색이 잘 안 돼 ROS_STATIC_PEERS 로 줌), REAL_WS (기본 저장소 루트)
if [ "${REAL_ROBOT:-0}" = 1 ]; then
  [ -n "${REAL_DOMAIN_ID:-}" ] \
    || { echo "실물 모드: sim/sim.local.env 에 REAL_DOMAIN_ID=<로봇 도메인> 을 적으세요" >&2; return 2 2>/dev/null || exit 2; }
  if [ -z "${REAL_PEERS:-}" ] && [ -n "${REAL_HOST:-}" ]; then
    # 로봇이 꺼져 있으면 getent 가 실패한다 (set -e·pipefail 로 조용히 끝나지 않게 || true)
    REAL_PEERS="$(getent hosts "$REAL_HOST" | awk '{print $1; exit}' || true)"
    [ -n "$REAL_PEERS" ] || echo "($REAL_HOST 주소를 못 찾음 — 자동 탐색만 씀)" >&2
  fi
  SIM_MODE=native
  export REAL_FLIP="${REAL_FLIP:-0}"   # say.py 가 장소를 지도 좌표로 바꿀 때 씀 (sim/say_real.sh)
  ENV_ROS="export ROS_DOMAIN_ID=$REAL_DOMAIN_ID${REAL_PEERS:+ ROS_STATIC_PEERS=$REAL_PEERS}; \
source ${REAL_WS:-$REPO_ROOT}/install/setup.bash"
  # Nav2 를 Wi-Fi 중계로 띄우면 (recycle_navigation navigation.launch.py robot_ip:=…) Nav2 는 노트북 안
  # local_domain(31) 에 있다 → 이동 목표(/navigate_to_pose)만 그 도메인·같은 DDS 설정으로 보낸다
  if [ -n "${REAL_NAV_DOMAIN:-}" ]; then
    NAV_ENV_ROS="source ${REAL_WS:-$REPO_ROOT}/install/setup.bash; export ROS_DOMAIN_ID=$REAL_NAV_DOMAIN \
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= \
FASTDDS_DEFAULT_PROFILES_FILE=\$(ros2 pkg prefix recycle_navigation)/share/recycle_navigation/config/fastdds_slam.xml"
    export NAV_ENV_ROS
  fi
fi

# ROS 환경에서 명령 실행 (끝날 때까지 기다림)
ros_sh() {
  if [ "$SIM_MODE" = native ]; then bash -c "$ENV_ROS; $1"
  else docker exec "$ROSC" bash -c "$ENV_ROS; $1"; fi
}
# 터미널에서 Ctrl-C 를 받아야 하는 명령 (예: Nav2 goal 보내고 기다리기)
ros_sh_tty() {
  if [ "$SIM_MODE" = native ]; then bash -c "$ENV_ROS; $1"
  elif [ -t 0 ]; then docker exec -it "$ROSC" bash -c "$ENV_ROS; $1"
  else docker exec "$ROSC" bash -c "$ENV_ROS; $1"; fi
}
# ROS 쪽 작업 폴더의 파일 내용 (로그 확인용)
ros_cat() {
  if [ "$SIM_MODE" = native ]; then cat "$ROS_WORK/$1" 2>/dev/null
  else docker exec "$ROSC" cat "$ROS_WORK/$1" 2>/dev/null; fi
}
