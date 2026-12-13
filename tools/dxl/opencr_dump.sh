#!/bin/bash
# U2D2 없이 모터 설정 읽기: OpenCR 를 잠깐 중계(usb_to_dxl)로 바꿔 dump 하고, 끝나면(실패해도) 로봇 펌웨어 V261126F3 로 되돌린다.
# 로봇 컴퓨터(Pi·Jetson, arm64)나 OpenCR 를 꽂은 노트북(x86) 어디서든. 로봇 기동은 끄고, 배터리 12V 켜고, 팔을 접어 둔다.
#
#   tools/dxl/opencr_dump.sh setup $(hostname) [포트]   팀 기준(tools/dxl/standard.json)으로 맞추고 robots/<호스트>.json 저장
#   tools/dxl/opencr_dump.sh $(hostname) [포트]         읽기만 → robots/<호스트>.json
#   tools/dxl/opencr_dump.sh zero $(hostname) [포트]    관절 영점 확인 (팔을 ㄱ자로 잡고 Enter)
set -u
cmd=dump
case ${1:-} in setup|zero) cmd=$1; shift ;; esac
name=${1:?사용: tools/dxl/opencr_dump.sh [setup|zero] <호스트이름> [포트]}
port=${2:-/dev/ttyACM0}
root=$(cd "$(dirname "$0")/../.." && pwd)
fw=$root/ros2/platform/firmware/opencr_fw
robot_fw=$fw/share_V261126F3/turtlebot3_manipulation_fast.opencr
relay_fw=$fw/build_u2d/usb_to_dxl.opencr
case $(uname -m) in aarch64|arm64) ld=$fw/share_V261126F3/opencr_ld_shell_arm64 ;; *) ld=$fw/share_V261126F3/opencr_ld_shell_x86 ;; esac
chmod +x "$ld"

[ -e "$port" ] || { echo "$port 없음 (OpenCR USB 확인)"; exit 1; }
[ "$(md5sum "$robot_fw" | cut -d' ' -f1)" = 302e94988e5c2c2b7ae216fa0c515544 ] || { echo "로봇 펌웨어 md5 불일치 — 중단"; exit 1; }
if fuser "$port" >/dev/null 2>&1; then echo "$port 를 다른 프로그램이 쓰는 중 (robot.launch.py 끄기)"; exit 1; fi

flash() { "$ld" "$port" 115200 "$1" 1 2>&1 | grep -E "CRC|jump_to_fw|Fail|fail" ; sleep 8; }
restore() {
  echo "== 로봇 펌웨어 되돌리기 (V261126F3)"
  flash "$robot_fw"
  python3 -I - "$root" "$port" <<'EOF'
import sys, time; sys.path.insert(0, sys.argv[1] + "/ros2/platform/third_party/dynamixel_sdk/src")
from dynamixel_sdk import PortHandler, PacketHandler
ph, pk = PortHandler(sys.argv[2]), PacketHandler(2.0); ph.openPort(); ph.setBaudRate(1000000)
for _ in range(10):
    if pk.ping(ph, 200)[1] == 0: break
    time.sleep(1)
v, r, _ = pk.read4ByteTxRx(ph, 200, 42)
print("로봇 펌웨어 응답 OK, 배터리 %.2f V" % (v / 100) if r == 0 else "!! OpenCR 응답 없음 → README 의 부트로더 모드로 다시 올릴 것")
EOF
}
trap restore EXIT

echo "== 중계 펌웨어 올리기"
flash "$relay_fw"
echo "== 모터 설정 ($cmd)"
python3 -I "$root/tools/dxl/dxl_check.py" "$cmd" --name "$name" --port "$port" "${@:3}"
