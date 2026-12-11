# 노트북 터미널을 로봇에 연결한다:  source <solo 작업 공간>/scripts/env.bash  (~/recycle_solo_ws 또는 팀 저장소 solo/)
# - ROS 2 Lyrical + 이 작업공간(빌드했으면)
# - 로봇 도메인, Pi 고정 주소(ROS_STATIC_PEERS), Fast DDS 연결 한도 32 설정
_solo_scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_solo_ws="$(dirname "$_solo_scripts")"
source "$_solo_scripts/robot.env"
# 노드들이 data/·scripts/ 를 찾는 곳 (recycle_solo/solo_paths.hpp). 이 파일이 있는 작업 공간
export SOLO_WS="$_solo_ws"
source /opt/ros/lyrical/setup.bash
if [ -f "$_solo_ws/install/setup.bash" ]; then
  source "$_solo_ws/install/setup.bash"
fi

_solo_pi_ip="$(getent hosts "$ROBOT_HOST" | awk '{print $1; exit}')"
if [ -z "$_solo_pi_ip" ]; then
  echo "env: $ROBOT_HOST 주소를 못 찾음 — 로봇이 켜져 있고 같은 Wi-Fi 인지 확인" >&2
fi
export ROS_DOMAIN_ID="$ROBOT_DOMAIN_ID"
export ROS_STATIC_PEERS="$_solo_pi_ip"
# 노트북에 노드가 많으면 기본 한도(4)에 걸려 늦게 뜬 노드가 Pi 토픽을 못 받는다 → 한도 32
export FASTDDS_DEFAULT_PROFILES_FILE="$_solo_ws/config/fastdds_wide_peers.xml"
echo "env: 도메인 $ROS_DOMAIN_ID, Pi $ROBOT_HOST (${_solo_pi_ip:-주소 없음})"
unset _solo_scripts _solo_ws _solo_pi_ip
