#!/usr/bin/env bash
# 팀원(jihoon) Lens-0 + ACT 집기를 pa05 로 한 번 실행한다. mission_node (pick_method:=act) 가 부르고, 혼자 시험할 때도 쓴다.
#   scripts/act_pick.sh can|pet|carton
# 종료 코드: 0 = 쥐고 운반 자세로 올림, 그 밖 = 실패 (팀 act_runner: 1 HOLD, 2 빈손, 3 대상 없음, 4 재접근 필요)
#
# 코드는 팀 저장소 tools/act_pick_pa22 (로봇별 관절 영점 변환 joint_zero 가 있는 develop 판),
# 모델은 Drive real_v6 50K (12-08 README). real_v6 는 --no-aim 으로 학습되어 --lock-j1 을 쓰지 않는다.
# 옵션 (환경변수)
#   PICK_CKPT   체크포인트 (기본 ~/real_v6_050000/pretrained_model)
#   TEAM_WS     팀 저장소 (기본 ~/PA_lv3_assignment_james, install/ 이 있어야 함)
#   ACT_ARGS    act_runner 에 더 줄 인자 (예: "--max-cycles 5")
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
source "$here/robot.env"

case "${1:-}" in
  can) command="캔을 집어" ;;
  pet) command="페트병을 집어" ;;
  carton) command="종이팩을 집어" ;;
  *) echo "사용: act_pick.sh can|pet|carton" >&2; exit 2 ;;
esac

team_ws="${TEAM_WS:-$HOME/PA_lv3_assignment_james}"
# 실행기는 solo 사본(act_pick/, 팀 tools/act_pick_pa22 복사 + Gate busy 재전송). 팀 install(메시지)·URDF 는 팀 저장소 것
act_dir="$(dirname "$here")/act_pick"
# URDF 는 pa05 용 사본 (손목 카메라 pitch 0.4851 rad). 팀 develop 은 12-09 papimon 재측정값 0.5501 (+3.7°) 로 바꿨는데
# pa05 에 쓰면 물체 높이가 1.5~2 cm 낮게 재지고 잡는 자리가 물체 뒤로 밀린다 (12-11: 12-10 21:39 팀 저장소 rebase 뒤 HOLD(measure)·뒤 잡기).
# align_node 의 바닥 맞춤 높이는 어제·오늘 같았다 → 카메라는 그대로, 모델 값만 바뀐 것
export RECYCLE_URDF="${RECYCLE_URDF:-$(dirname "$here")/config/recycle_bot_pa05.urdf}"
# ik_finish_pa22.py 가 팀 tools/analysis 의 arm_ik·urdf_kin 을 쓴다 (사본 위치에서는 상대 경로로 못 찾음, 12-09)
export PYTHONPATH="$team_ws/tools/analysis${PYTHONPATH:+:$PYTHONPATH}"
[ -f "$team_ws/install/setup.bash" ] || { echo "팀 저장소 빌드가 없음: $team_ws/install" >&2; exit 1; }

# Lens-0·ACT 가상환경 경로 (ACT_PY, LENS_PY, LENS_ROOT ...)
source "$HOME/act_pick_env/env.bash"
# pa05 실측값: 관절 영점 (PICK_JOINT_ZERO) 등. 이 값으로 pa22 기준 모델 입출력을 pa05 관절로 바꾼다
set -a
source "$act_dir/robots/pa05.env"
set +a
# pa05.env 의 빈 칸(ROBOT_DOMAIN_ID= 등)이 solo 값을 지우지 않게 robot.env 를 다시 읽는다 (12-09: 도메인이 비어 0 으로 떴다)
source "$here/robot.env"
export PICK_CKPT="${PICK_CKPT:-$HOME/real_v6_050000/pretrained_model}"
export RECYCLE_WS="$team_ws"

# pick.sh 는 ~/.<로봇>_ip 의 주소로 Pi 에 ssh 해서 hostname 을 확인한다
pi_ip="$(getent hosts "$ROBOT_HOST" | awk '{print $1; exit}' || true)"
[ -n "$pi_ip" ] || { echo "$ROBOT_HOST 주소를 못 찾음" >&2; exit 1; }
export PI_USER="${PI_USER:-pa05}" PI_HOSTNAME=pa05 PI_IP_FILE="$HOME/.pa05_ip"
echo "$pi_ip" > "$PI_IP_FILE"
export ROBOT_DOMAIN_ID="$ROBOT_DOMAIN_ID"   # robot.env (55). pick.sh 기본 22 는 다른 로봇이라 꼭 덮어쓴다
export FASTDDS_DEFAULT_PROFILES_FILE="$(dirname "$here")/config/fastdds_wide_peers.xml"
# solo 미션은 팀 act_pick_server 를 띄우지 않는다
export PICK_ALLOW_WITH_SERVER=1

# pa05 그리퍼 (닫을수록 값이 커짐 → open_sign -1). 빈손으로 끝까지 닫으면 0.0150 (README 12-07 실측).
# 여는 폭: 0.015 − 0.030 = −0.015 (URDF 하한). 12-09: −0.013 이면 손목 화면에서 왼쪽 손가락이 학습 사진보다 캔 쪽으로 들어와, 끝까지 연다. pick.sh 기본 0.033 은 하한을 넘어 Gate 가 거부한다
# 그리퍼 방향 확인 동작(--probe-gripper, pick.sh 기본)은 끈다: 열린 상태(−0.014)에서 −0.02 더 움직이면 하한을 넘어
# Gate 가 거부한다 (12-09 시험, pick_robot.sh 도 같은 이유로 끔). 방향은 위 open_sign 으로 준다
# 캔은 Lens 종류 재확인을 끈다: 같은 캔을 carton·pet 으로 3 번 연속 잘못 봐서 팔을 뻗지도 않고 끝났다
# (12-10 act_runs 120727·122840·142446, HOLD(target_wrong_class)). 종류는 align_node 가 이미 판정했다.
# 다시 켜려면 VERIFY_CAN=1
verify_args=()
if [ "$1" = can ] && [ "${VERIFY_CAN:-0}" != 1 ]; then
  verify_args=(--no-verify-class)
fi
grip_args=("${verify_args[@]}" --gripper-closed "${GRIPPER_CLOSED:-0.015}" --gripper-open-sign "${GRIPPER_OPEN_SIGN:--1}" --open-span "${OPEN_SPAN:-0.030}"
           --no-probe-gripper)

# ACT 는 접힌 시작 자세(rest)에서 시작해야 한다 (pick_robot.sh 와 같이 그리퍼는 건드리지 않음)
(
  source /opt/ros/lyrical/setup.bash
  source "$team_ws/install/setup.bash"
  export ROS_DOMAIN_ID="$ROBOT_DOMAIN_ID" ROS_STATIC_PEERS="$pi_ip"
  python3 -B "$act_dir/rest.py" --no-gripper
)

# ACT_MODE=hybrid (기본): Drive 묶음 README.md 권장 — 스트림 ACT 접근 + Depth 3D IK 마무리.
#   드라이버를 ACT_STREAM=1 scripts/robot_up.sh 로 띄워야 한다 (스트림 게이트)
# ACT_MODE=pure: Google Doc README 의 순수 ACT (12-09 시험 1~13차, 정면 캔에서 joint1 이 왼쪽으로 빗나감)
# shellcheck disable=SC2086
if [ "${ACT_MODE:-hybrid}" = pure ]; then
  exec bash "$act_dir/pick.sh" "$command" --no-aim --vmax 0.55 --exec-steps 10 --smooth 5 \
    --lens-tries 1 --lens-agree 1 --busy-pad 0.6 "${grip_args[@]}" ${ACT_ARGS:-}
fi
# --ik-switch 0.07 (README 0.14): 0.14 면 팔 기준 ~20 cm 캔에서 ACT 를 거의 안 거치고 바로 IK (12-09 15·17차)
# --stream-resume 8 (기본 3): pa05 는 팔을 뻗을수록 joint2 가 ~0.04 rad 처져 "목표 미도달" 로 4번쯤 끊긴다 (20차 실패, 21·22차 성공)
# --stream-arrive-tol 0.05 (원본 0.03 고정): 처짐을 "도착" 으로 인정해 끊김 자체를 줄인다 (12-09 사본에 옵션 추가)
exec bash "$act_dir/pick.sh" "$command" --stream --ens-k 0.01 --ik-finish --ik-switch 0.07 --stream-resume 8 --stream-arrive-tol 0.05 \
  --aim-geom --lock-j1 --virtual-j1 -2.36 --sweep-angle 0.7 \
  --vmax 1.2 --finish-vmax 1.2 --finish-speed 0.25 \
  --lens-tries 1 --lens-agree 1 "${grip_args[@]}" ${ACT_ARGS:-}
