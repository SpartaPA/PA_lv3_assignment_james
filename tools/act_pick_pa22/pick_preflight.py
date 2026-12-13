#!/usr/bin/env python3
"""팀 집기(pick.sh·act_runner)가 실행을 거부하는 조건을 미리 전부 검사. pick_robot.sh <로봇> check 로 실행."""
import os
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.parameter_client import AsyncParameterClient

HERE = Path(__file__).resolve().parent
E = os.environ
bad = []


def check(ok, name, fix=""):
    print(("  OK " if ok else "  XX ") + name + ("" if ok else f"  → {fix}"))
    if not ok:
        bad.append(name)


rclpy.init()
node = rclpy.create_node("pick_preflight")
gate = AsyncParameterClient(node, "/safety_gate")
values = None
if gate.wait_for_services(timeout_sec=15.0):
    f = gate.get_parameters(["stream.enabled", "stream.allow_hardware", "arm.max_velocity"])
    rclpy.spin_until_future_complete(node, f, timeout_sec=8.0)
    values = f.result().values if f.done() else None
check(values is not None, "Safety Gate 응답", "Pi bringup 확인")
if values:
    check(values[0].bool_value and values[1].bool_value, "실물 스트리밍 허용", "bringup 에 safety_stream_hardware:=true")
    check(values[2].double_value >= 1.2, f"팔 속도 상한 {values[2].double_value} ≥ 1.2", "safety_gate_pa22_stream.yaml")
topics = ["/joint_states", "/camera/color/image_raw/compressed", "/camera/color/camera_info",
          "/camera/aligned_depth_to_color/image_raw/compressedDepth", "/scan"]
end = time.time() + 10
while time.time() < end and not all(node.count_publishers(t) for t in topics):
    rclpy.spin_once(node, timeout_sec=0.2)
for t in topics:
    check(node.count_publishers(t) > 0, f"토픽 {t}", "Pi bringup 확인")
check(Path(E["PICK_CKPT"], "model.safetensors").is_file(), "ACT 모델 파일", E["PICK_CKPT"])
check(os.access(E.get("ACT_PY", ""), os.X_OK), "ACT 파이썬", "~/act_pick_env/env.bash")
check(Path("/tmp/lv3_lens.sock").is_socket(), "Lens 공유 소켓", "detect 탭(act_pick_server) 확인")
check(E.get("PICK_ALLOW_WITH_SERVER") == "1", "인식 서버와 동시 실행 허용", "pick_robot.sh")
ip = Path(E["PI_IP_FILE"]).read_text().strip()
r = subprocess.run(["ssh", "-i", os.path.expanduser("~/.ssh/id_ed25519"), "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                    f"{E['PI_USER']}@{ip}", "hostname"], capture_output=True, text=True, timeout=15)
check(r.stdout.strip() == E["PI_HOSTNAME"], f"Pi SSH {ip}", "robots/<이름>.env 의 IP, known_hosts")
if E.get("GRIPPER_CLOSED"):
    closed, sign = float(E["GRIPPER_CLOSED"]), int(E["GRIPPER_OPEN_SIGN"])
    for name, v in (("닫기", closed - sign * 0.004), ("열기", closed + sign * float(E.get("OPEN_SPAN") or 0.033))):
        check(-0.01501 <= v <= 0.02001, f"그리퍼 {name} 목표 {v:.3f} 이 한계 안", "robots/<이름>.env 그리퍼 값")
print("집기 조건 모두 정상" if not bad else f"집기 불가: {len(bad)}건")
raise SystemExit(1 if bad else 0)
