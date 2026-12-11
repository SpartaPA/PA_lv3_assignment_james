#!/usr/bin/env bash
# 2026-12-06: 자연어 명령 한 줄로 바로 집기 (dry run·별도 확인 없음). 사용: pick.sh "캔을 집어" [act_runner 추가 인자...]
# 기본값 = 12-05~06 실물 시험에서 정한 설정. 체크포인트는 PICK_CKPT 로 바꿀 수 있음.
# 안전: 관절 한계·Gate·바닥 보호·그리퍼 추종 검사(I-037)는 act_runner 안에서 자동으로 HOLD.
set -eo pipefail
if [ $# -lt 1 ] || [ -z "$1" ]; then
  echo 'usage: pick.sh "캔을 집어" [extra act_runner args] | pick.sh --daemon'; exit 2
fi
CMD="$1"; shift
# 팀 미션의 act_pick_server.py 와 같이 띄우지 않는다: 둘 다 /arm_controller·/gripper_controller 에 직접 명령해 팔 명령이 섞임 (12-07 PR 정리)
if pgrep -f "[a]ct_pick_server.py" >/dev/null && [ "${PICK_ALLOW_WITH_SERVER:-0}" != 1 ]; then
  echo "act_pick_server.py 가 이미 떠 있음 (팀 미션 집기). 끄고 실행하거나, 다른 로봇·도메인이면 PICK_ALLOW_WITH_SERVER=1"; exit 1
fi
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"  # follow ~/.local/bin/pick symlink
CKPT="${PICK_CKPT:-$HOME/waffle_ex/act_test/runs/real_v5/checkpoints/030000/pretrained_model}"
# 로봇별 값 (기본 = pa22 로봇). 다른 로봇: PI_USER, PI_HOSTNAME, PI_IP_FILE, ROBOT_DOMAIN_ID, RECYCLE_WS 지정
PI_USER="${PI_USER:-pa22}"; PI_HOSTNAME="${PI_HOSTNAME:-pa22}"; PI_IP_FILE="${PI_IP_FILE:-$HOME/.pa22_ip}"
ROBOT_DOMAIN_ID="${ROBOT_DOMAIN_ID:-22}"
if [ -z "${RECYCLE_WS:-}" ]; then
  if [ -d "$HERE/../../install/recycle_interfaces" ] && [ -f "$HERE/../../install/setup.bash" ]; then
    RECYCLE_WS="$(cd "$HERE/../.." && pwd)"
  else
    RECYCLE_WS="$HOME/waffle_ex/PA_james_test/PA_lv3_assignment_james"
  fi
fi
# rosbot 과 같은 환경 (.bashrc 함수는 비대화형 셸에서 안 읽히므로 여기서 직접 설정)
IP=$(cat "$PI_IP_FILE" 2>/dev/null || true)
PI_OK=0
if [ "${PICK_ALLOW_WITH_SERVER:-0}" = 1 ] && [ -S "/tmp/pickd-$UID.sock" ]; then
  PI_OK=1  # Mission preflight verified ROS and pickd; SSH is not needed per pick.
elif [ -n "$IP" ]; then
  for _ in 1 2 3; do
    if timeout 8 ssh -i ~/.ssh/id_ed25519 -o BatchMode=yes -o ConnectTimeout=5 "$PI_USER@$IP" hostname 2>/dev/null | grep -qx "$PI_HOSTNAME"; then
      PI_OK=1; break
    fi
    sleep 0.5
  done
fi
if [ "$PI_OK" -ne 1 ]; then
  echo "Pi IP 확인 실패: $PI_USER@$IP (expected hostname=$PI_HOSTNAME, IP file=$PI_IP_FILE)"; exit 1
fi
set +u
source /opt/ros/lyrical/setup.bash
source "$RECYCLE_WS/install/setup.bash"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN_ID ROS_STATIC_PEERS=$IP
if [ -z "${FASTDDS_DEFAULT_PROFILES_FILE:-}" ] && [ -f "$HERE/fastdds_udp_4mb.xml" ]; then
  export FASTDDS_DEFAULT_PROFILES_FILE="$HERE/fastdds_udp_4mb.xml"
fi
echo "ROS 로봇 환경: DOMAIN $ROBOT_DOMAIN_ID, Pi $IP"
if [ "$CMD" = "--daemon" ]; then
  exec python3 -B "$HERE/pickd.py"
fi
CALIB_ARGS=()
REST_CALIB=~/.ros/gripper_calib_rest.json
read_pi_calib() {
  J=$(timeout 8 ssh -i ~/.ssh/id_ed25519 -o BatchMode=yes "$PI_USER@$IP" cat .ros/gripper_calib.json 2>/dev/null || true)
}

# rest 를 Pi 에서 실행하면 보정 파일이 Pi 에 생김 -> 노트북 것보다 새로우면 가져와서 씀
PI_REST=
if [ "${PICK_ALLOW_WITH_SERVER:-0}" != 1 ]; then
  PI_REST=$(timeout 8 ssh -i ~/.ssh/id_ed25519 -o BatchMode=yes "$PI_USER@$IP" cat .ros/gripper_calib_rest.json 2>/dev/null || true)
fi
if [ -n "$PI_REST" ]; then
  python3 - "$REST_CALIB" "$PI_REST" <<'PY' || true
import json, sys
from pathlib import Path
dst, pi = Path(sys.argv[1]).expanduser(), json.loads(sys.argv[2])
try:
    old = json.loads(dst.read_text()) if dst.exists() else {"stamp": -1}
except ValueError:
    old = {"stamp": -1}
if pi.get("stamp", -1) > old.get("stamp", -1):
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(pi) + "\n")
PY
fi

if [ -f "$REST_CALIB" ] && [ "${PICK_ALLOW_WITH_SERVER:-0}" != 1 ]; then
  read_pi_calib
  if read -r CR OS < <(python3 - "$REST_CALIB" "$J" <<'PY'
import json
import math
from pathlib import Path
import sys

try:
    rest = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
    pi = json.loads(sys.argv[2])
    closed, sign = rest["closed_raw"], rest["open_sign"]
    if (math.isfinite(rest["stamp"]) and math.isfinite(pi["stamp"])
            and rest["stamp"] > pi["stamp"] and math.isfinite(closed) and sign in (-1, 1)):
        print(closed, int(sign))
except (OSError, ValueError, TypeError, KeyError):
    pass
PY
  ); then
    echo "gripper calib from rest: closed_raw=$CR open_sign=$OS"
    CALIB_ARGS=(--gripper-closed "$CR" --gripper-open-sign "$OS")
  fi
fi

if [ "${#CALIB_ARGS[@]}" -eq 0 ] && [ "${PICK_ALLOW_WITH_SERVER:-0}" != 1 ]; then
  # 토픽은 startup_home 노드가 살아 있을 때만 나옴. 없으면 Pi 파일 사용.
  OS=
  if TOPIC=$(timeout 6 ros2 topic echo --once /gripper_calib 2>/dev/null); then
    read -r CR OS < <(awk '/^data:/{data=1; next} data && $1 == "-" {v[++n]=$2} END {if (n>=2) printf "%s %.0f\n", v[1], v[2]}' <<< "$TOPIC") || true
    if [ -n "${CR:-}" ] && { [ "$OS" = "1" ] || [ "$OS" = "-1" ]; }; then
      CALIB_ARGS=(--gripper-closed "$CR" --gripper-open-sign "$OS")
    fi
  else
    if [ -z "${J+x}" ]; then
      read_pi_calib
    fi
    if [ -n "$J" ]; then
      read -r CR OS < <(python3 -c 'import json,sys; d=json.loads(sys.argv[1]); print(d["closed_raw"], int(d["open_sign"]))' "$J")
      echo "gripper calib from Pi file: closed_raw=$CR open_sign=$OS"
      CALIB_ARGS=(--gripper-closed "$CR" --gripper-open-sign "$OS")
    fi
  fi
  if [ "$OS" = "1" ]; then
    echo "WARNING: open_sign=+1 은 오판 사례가 있음(I-037). rest.py 를 다시 실행해 보정하세요. 그리퍼가 안 따라오면 runner 가 자동으로 HOLD 함"
  fi
fi
RUNNER="$HERE/act_runner.py"
AIM_ARGS=()  # 2026-12-06 user: aim on by default (--no-aim to disable)
USER_ARGS=()
for arg in "$@"; do
  if [ "$arg" = "--aim" ]; then
    AIM_ARGS=()
  else
    USER_ARGS+=("$arg")
  fi
done
# 모델 입력: mask_axis (real_v5·v6) 또는 env3d (real_v7c, 9D 3D 위치). pick_robot.sh 가 v7c 파일을 찾으면 env3d
if [ "${PICK_ENV:-mask_axis}" = env3d ]; then ENV_ARGS=(--env-3d); FLOOR_Z=0.022; else ENV_ARGS=(--env-mask-axis); FLOOR_Z=0.03; fi
set -- --command "$CMD" --ckpt "$CKPT" \
  --gripper-mode model "${ENV_ARGS[@]}" --near-retry "${AIM_ARGS[@]}" --open-span 0.033 --floor-z "$FLOOR_Z" --probe-gripper \
  --speed 1.0 --vmax 0.4 --exec-steps 15 --max-cycles 15 --return-to carry --execute "${CALIB_ARGS[@]}" "${USER_ARGS[@]}"
if [ -S "/tmp/pickd-$UID.sock" ]; then
  exec python3 -B "$HERE/pickd.py" --client "$RUNNER" "$@"
fi
exec python3 "$RUNNER" "$@"
