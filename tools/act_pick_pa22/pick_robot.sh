#!/bin/bash
# 팀 공용 집기 실행. 옵션은 여기(모든 로봇 같음), 로봇마다 다른 실측값은 robots/<이름>.env.
#   pick_robot.sh papimon "캔을 집어"          # 접힌 시작 자세 → 집기
#   pick_robot.sh papimon "캔을 집어" --dry    # 팔을 움직이지 않고 파이프라인만 확인
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
if [ -f "$HERE/robots/$1.env" ]; then ROBOT="$1"; shift; else ROBOT="$PICK_ROBOT"; fi
CMD="$1"; shift
[ -f "$HERE/robots/$ROBOT.env" ] && [ -n "$CMD" ] || { echo "사용: pick_robot.sh <$(ls "$HERE/robots" | sed 's/\.env//' | paste -sd'|')> \"캔을 집어\" [--dry]"; exit 2; }
[ -f ~/act_pick_env/env.bash ] && source ~/act_pick_env/env.bash
set -a; source "$HERE/robots/$ROBOT.env"; set +a
export PI_IP_FILE="$HOME/.${ROBOT}_ip"
if [ "$ROBOT" = papimon ] && [ "$CMD" = check ]; then
  ROBOT_IP=$(bash "$HERE/../real/resolve_robot_ip.sh" "$PI_HOSTNAME" "$PI_USER") || exit 1
fi
if [ "$CMD" = daemon ] && [ -s "$PI_IP_FILE" ]; then
  ROBOT_IP=$(cat "$PI_IP_FILE")
fi
[ -n "$ROBOT_IP" ] && [ ! -s "$PI_IP_FILE" ] && printf '%s\n' "$ROBOT_IP" > "$PI_IP_FILE"
[ -n "$ROBOT_DOMAIN_ID" ] || unset ROBOT_DOMAIN_ID
# pick.sh 는 act_pick_server 가 떠 있으면 거부한다. 우리 서버는 인식·Lens 만 맡고 팔은 안 움직이므로 허용
export PICK_ALLOW_WITH_SERVER=1
export ACT_ALLOW_REACH_OVERFLOW=1
# real_v7c 를 다 받았으면 (safetensors 헤더 + 데이터 길이 = 파일 크기) 자동으로 v7c + env3d + 카메라 pitch 보정.
# 학습 URDF pitch 0.4851, 지금 0.5501 (12-09 줄자) → 모델 입력만 -0.065 rad 로 학습 조건 맞춤. PICK_CKPT 를 주면 그것을 쓴다
V7C="$HOME/models/real_v7c_050000/pretrained_model"
if [ -z "${PICK_CKPT:-}" ] && [ -s "$V7C/config.json" ] && python3 - "$V7C/model.safetensors" <<PY
import json, os, struct, sys
p = sys.argv[1]
with open(p, "rb") as f:
    n = struct.unpack("<Q", f.read(8))[0]
    h = json.loads(f.read(n))
end = max(v["data_offsets"][1] for k, v in h.items() if k != "__metadata__")
sys.exit(0 if 8 + n + end == os.path.getsize(p) else 1)
PY
then
  export PICK_CKPT="$V7C" PICK_ENV=env3d ENV3D_PITCH_FIX="${ENV3D_PITCH_FIX:--0.065}"
fi
export PICK_CKPT="${PICK_CKPT:-$HOME/models/real_v6_050000/pretrained_model}"
echo "집기 모델: $PICK_CKPT (입력 ${PICK_ENV:-mask_axis}, pitch 보정 ${ENV3D_PITCH_FIX:-0})" >&2
export RECYCLE_WS="${RECYCLE_WS:-$HOME/lv3_ws}"
# 이 PC 에서 act_pick_server 가 Lens 를 띄워 두었으면 그것 하나만 쓴다
[ -S /tmp/lv3_lens.sock ] && export LENS_PY="$HERE/lens_proxy.py"
export FASTDDS_DEFAULT_PROFILES_FILE="$HERE/../../sim/fastdds/wide_peers.xml" ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# PR #107 · 드라이브 README(12-08) 의 실물 권장 설정 그대로. Pi 는 cfg/safety_gate_pa22_stream.yaml 로 띄워야 한다
ARGS=(--stream --ens-k 0.01 --ik-finish --ik-switch 0.14 --stream-arrive-tol 0.05 --stream-resume 8 --gate-topic-ok --no-limit-hold
      --aim-geom --lock-j1 --virtual-j1 -2.36 --sweep-angle 0.7
      --no-probe-gripper --vmax 2.4 --finish-vmax 1.2 --finish-speed 0.25
      --lens-tries 3 --lens-agree 1 --urdf "$HERE/../../models/robot/recycle_bot.urdf"
      --min-mask-cy 0.0 --trust-lens --no-verify-class --close-always)  # 12-11: 재판정 제거 (near-retry·verify 끔, Lens 첫 응답 그대로)
# 12-09 실물: 보류 규칙 최소화. 화면 높이로 "멂" 판정 (min-mask-cy 0.45) 끔 → 실제로 닿는지는 IK 측정이 본다.
# 상자가 여럿이면 가까운 것으로 다시 물음 (near-retry). 종류 확인 (verify-class) 은 남김: 끄면 화면 아래 자기 그리퍼를 물체로 잡는다 (12-09 18:00 사진)
[ -n "$GRIPPER_CLOSED" ] && [ -n "$GRIPPER_OPEN_SIGN" ] && ARGS+=(--gripper-closed "$GRIPPER_CLOSED" --gripper-open-sign "$GRIPPER_OPEN_SIGN")
[ -n "$OPEN_SPAN" ] && USER_SPAN=(--open-span "$OPEN_SPAN") || USER_SPAN=()
source /opt/ros/lyrical/setup.bash; source "$RECYCLE_WS/install/setup.bash"
export ROS_DOMAIN_ID="${ROBOT_DOMAIN_ID:-$ROS_DOMAIN_ID}" ROS_STATIC_PEERS="$(cat "$PI_IP_FILE")"
# The daemon only loads models and waits on a local socket. Robot SSH and
# calibration checks belong to a pick request, not passive server startup.
[ "$CMD" = daemon ] && exec python3 -B "$HERE/pickd.py"
[ "$CMD" = check ] && exec python3 -B "$HERE/pick_preflight.py"   # 집기 거부 조건 일괄 점검
if [ "$1" = "--dry" ]; then
  exec python3 -B "$HERE/act_runner.py" --command "$CMD" --ckpt "$PICK_CKPT" --gripper-mode model $([ "${PICK_ENV:-}" = env3d ] && echo --env-3d || echo --env-mask-axis) \
    --open-span 0.033 --floor-z $([ "${PICK_ENV:-}" = env3d ] && echo 0.022 || echo 0.03) --max-cycles 2 "${ARGS[@]}"
fi
# mission handover already moved the arm to pre-grasp through control_master.
# Calling REST here races that /arm_task goal and makes arm_task_server reject
# the actual pre-grasp as busy. Standalone manual picks still restore REST.
if [ "${PICK_ALLOW_WITH_SERVER:-0}" != 1 ]; then
  python3 -B "$HERE/rest.py" --no-gripper || exit 1
fi
exec bash "$HERE/pick.sh" "$CMD" "${ARGS[@]}" "${USER_SPAN[@]}" "$@"
