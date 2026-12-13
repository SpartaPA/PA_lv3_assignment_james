#!/usr/bin/env bash
# Pi 에서 로봇 드라이버를 켠다 (바퀴·라이다·손목 카메라·팔·그리퍼·안전 게이트). Ctrl+C 로 끈다.
# 드라이버는 Pi 에 이미 설치된 팀 bringup(recycle_bringup robot.launch.py)을 그대로 실행만 한다.
#   scripts/robot_up.sh
# 옵션 (환경변수)
#   SAFETY_PARAMS=<Pi 경로>  안전 게이트 설정 파일. 기본은 bringup 기본값 (팔 충돌 검사 켜짐)
#   CAMERA_PROFILE=640,480,6 손목 카메라 해상도·fps. Wi-Fi 가 막히지 않게 기본 6 fps
#   ACT_STREAM=1             ACT 하이브리드 집기(act_pick.sh, Drive README 권장)용: 스트림 게이트 설정(팔 충돌 검사 끔!)
#                            + safety_stream_hardware:=true, 카메라 기본 15 fps. 전원 스위치 옆에서만 쓴다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(dirname "$here")"
source "$here/robot.env"

pi_ip="$(getent hosts "$ROBOT_HOST" | awk '{print $1; exit}' || true)"
[ -n "$pi_ip" ] || { echo "$ROBOT_HOST 주소를 못 찾음 — 로봇이 켜져 있고 같은 Wi-Fi 인지 확인" >&2; exit 1; }
# Pi 가 노트북을 찾을 주소
laptop_ip="$(ip route get "$pi_ip" | sed -n 's/.* src \([0-9.]*\).*/\1/p')"

# Pi 쪽 Fast DDS 설정 (팀 파일과 이름이 겹치지 않게 solo_ 접두어)
scp -q "$ws/config/fastdds_wide_peers.xml" "$PI_SSH:.cache/solo_fastdds_wide_peers.xml"

if [ "${ACT_STREAM:-0}" = 1 ]; then
  CAMERA_PROFILE="${CAMERA_PROFILE:-640,480,15}"
  SAFETY_PARAMS="${SAFETY_PARAMS:-$PI_DRIVER_WS/tools/act_pick_pa22/cfg/safety_gate_pa22_stream.yaml}"
fi
# 로봇마다 다른 장착 (12-11): robot.env 의 ROBOT_SCAN_YAW·ROBOT_GRIPPER_REVERSED. 안 정하면 pa05 값 (1.5708·true),
# 빈 값("")으로 정하면 인자를 안 넘겨 Pi 의 기본값(RECYCLE_SCAN_YAW·RECYCLE_GRIPPER_REVERSED 환경변수, 없으면 0·false)을 쓴다
args="camera_profile:=${CAMERA_PROFILE:-640,480,6}"
scan_yaw="${ROBOT_SCAN_YAW-1.5708}"; gripper_reversed="${ROBOT_GRIPPER_REVERSED-true}"
[ -n "$scan_yaw" ] && args="$args scan_yaw:=$scan_yaw"
[ -n "$gripper_reversed" ] && args="$args gripper_reversed:=$gripper_reversed"
# 로봇별 추가 구동 인자 (robot.env, 예: pa3 의 right_wheel_reversed:=true). 없으면 아무것도 안 붙임
[ -n "${ROBOT_LAUNCH_ARGS:-}" ] && args="$args $ROBOT_LAUNCH_ARGS"
if [ "${ACT_STREAM:-0}" = 1 ]; then
  args="$args safety_stream_hardware:=true"
  echo "주의: 스트림 게이트 설정 — 팔 충돌 검사가 꺼진다. 전원 스위치 옆에서만" >&2
fi
if [ -n "${SAFETY_PARAMS:-}" ]; then
  args="$args safety_params:=$SAFETY_PARAMS"
fi

# 발제 필수 bag 녹화 (12-11): 팀 record.launch.py 를 같이 켠다 → Pi ~/recycle_bags (lv3.sh stop 이 노트북으로 옮김).
# 기본 꺼짐 (12-11: 켜면 Pi 부하로 제어 주기 밀림·모터 통신 끊김 의심) → 필요할 때 ROBOT_RECORD=1. 영상은 압축 컬러 5 Hz (record.launch 기본, 깊이 없음)
record=""
[ "${ROBOT_RECORD:-0}" = 1 ] && record="(ros2 launch recycle_bringup record.launch.py > /tmp/solo_record.log 2>&1 &) &&"
echo "Pi($pi_ip) 드라이버 켜기, 노트북 $laptop_ip, 도메인 $ROBOT_DOMAIN_ID, 녹화 ${ROBOT_RECORD:-0}"
exec ssh -t "$PI_SSH" "source $PI_DRIVER_WS/install/setup.bash \
  && export ROS_DOMAIN_ID=$ROBOT_DOMAIN_ID ROS_STATIC_PEERS=$laptop_ip \
     FASTDDS_DEFAULT_PROFILES_FILE=\$HOME/.cache/solo_fastdds_wide_peers.xml \
  && $record exec ros2 launch recycle_bringup robot.launch.py $args"
