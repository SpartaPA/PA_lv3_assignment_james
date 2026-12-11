#!/usr/bin/env python3
"""실물 미션을 시작해도 되는 상태인지 확인하고, 될 때까지 기다린다 (12-07).

sim/real_manual.sh 의 go·collect 가 /mission/collect 를 부르기 전에 쓴다.
노드가 막 떠서 /odom 을 아직 못 받았는데 수거를 보내 "/odom 없음 (control_master)" 으로 거절되거나,
노드 하나가 로봇 데이터를 못 받는 채로 회차가 시작돼 엉뚱한 실패를 내는 일을 막는다.

준비 = 아래가 모두 hold_s 동안 연속으로 참:
  1 제어     /control/status: odom_ok · scan_ok · arm_ready · mission_alive, 비상정지 아님
  2 안전     /safety/status: joint_state_ok · heartbeat_ok, 비상정지 아님
  3 카메라   /camera/color/image_raw/compressed 가 1 s 안의 새 것
  4 탐지기   모델 로딩 후 생성되는 /act_pick 액션 서버가 준비됨 (IDLE 추론 불필요)
  5 위치     /tf_mission 에 map→odom 이 3 s 안에 옴 (Nav2 AMCL — RViz 2D Pose Estimate 를 찍어야 생김)
  6 미션     /mission/status 가 회차 진행 중이 아님 (run_active false)
  7 ACT      --require-act 일 때 ACT 서버와 ACT handover 응답 노드가 연결됨

  python3 tools/real/ready_check.py [--timeout 120] [--hold 3] [--require-act | --camera-only]
종료 코드 0 = 준비됨, 1 = 시간 안에 못 됨 (빠진 항목을 출력).
"""
import argparse
import json
import os
import socket
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from tf2_msgs.msg import TFMessage

from recycle_interfaces.action import ActPick
from recycle_interfaces.msg import ControlStatus, DetectedObjectArray, MissionStatus, SafetyStatus

STATUS_MAX_AGE = 3.0   # 상태 메시지는 1 Hz 안팎 → 3 s 안에 와야 살아 있음


class Ready:
    def __init__(self, node, require_act=False, camera_only=False):
        self.node = node
        self.camera_only = camera_only
        self.act = ActionClient(node, ActPick, "/act_pick") if require_act else None
        self.detector = self.act or (ActionClient(node, ActPick, "/act_pick") if not camera_only else None)
        self.t = {}        # 이름 → 마지막으로 받은 시각 (monotonic)
        self.msg = {}
        be = qos_profile_sensor_data
        node.create_subscription(CompressedImage, "/camera/color/image_raw/compressed",
                                 lambda m: self.got("camera", None), be)
        if camera_only:
            return
        node.create_subscription(ControlStatus, "/control/status", lambda m: self.got("control", m), be)
        node.create_subscription(SafetyStatus, "/safety/status", lambda m: self.got("safety", m), be)
        node.create_subscription(MissionStatus, "/mission/status", lambda m: self.got("mission", m), be)
        node.create_subscription(DetectedObjectArray, "/recycle/objects", lambda m: self.got("detector", None), be)
        node.create_subscription(TFMessage, "/tf_mission", self.on_tf, be)

    def got(self, name, m):
        self.t[name] = time.monotonic()
        if m is not None:
            self.msg[name] = m

    def on_tf(self, m):
        if any(tr.header.frame_id == "map" for tr in m.transforms):
            self.got("map", None)

    def age(self, name):
        return time.monotonic() - self.t[name] if name in self.t else float("inf")

    def missing(self):
        """준비 안 된 항목 설명 목록 (빈 목록 = 준비됨)"""
        out = ["3 카메라: 손목 카메라 사진이 1 s 안에 안 옴"] if self.age("camera") > 1.0 else []
        if self.camera_only:
            return out
        if self.age("control") > STATUS_MAX_AGE:
            out.append("1 제어: /control/status 안 옴 (미션 탭 control_master)")
        else:
            c = self.msg["control"]
            bad = [n for n, ok in (("odom", c.odom_ok), ("scan", c.scan_ok), ("팔 서버", c.arm_ready),
                                   ("mission 생존", c.mission_alive)) if not ok]
            if c.estop_latched:
                bad.append("비상정지 걸림")
            if bad:
                out.append("1 제어: " + ", ".join(bad) + " (Pi bringup·라이다·연결 확인)")
        if self.age("safety") > STATUS_MAX_AGE:
            out.append("2 안전: /safety/status 안 옴 (Pi bringup safety_gate)")
        else:
            s = self.msg["safety"]
            bad = [n for n, ok in (("관절 상태", s.joint_state_ok), ("heartbeat", s.heartbeat_ok)) if not ok]
            if s.estop_latched:
                bad.append("비상정지 걸림")
            if bad:
                out.append("2 안전: " + ", ".join(bad) + (f" ({s.last_reason})" if s.last_reason else ""))
        if not self.detector.server_is_ready():
            out.append("4 탐지기: 모델 로딩 후 /act_pick 서버 준비 대기 (detect 탭)")
        if self.age("map") > 3.0:
            out.append("5 위치: map→odom 없음 — RViz 에서 2D Pose Estimate 로 시작 위치를 찍을 것")
        if self.age("mission") > STATUS_MAX_AGE:
            out.append("6 미션: /mission/status 안 옴 (미션 탭)")
        elif self.msg["mission"].run_active:
            out.append(f"6 미션: 회차 {self.msg['mission'].run_id} 진행 중 (sim/real_manual.sh stop)")
        # 노드가 죽어도 상태 토픽만으로는 안 걸린다 (12-08: perception_master segfault 인데 "모두 정상" → 수거 거절)
        # ponytail: 이름만 확인, 죽은 직후 DDS lease 동안은 남아 보일 수 있음
        alive = set(self.node.get_node_names())
        dead = [n for n in ("mission_master", "control_master", "perception_master", "bin_tags") if n not in alive]
        if dead:
            out.append("8 노드: " + ", ".join(dead) + " 없음 (mission 탭)")
        if self.act is not None:
            daemon_socket = f"/tmp/pickd-{os.getuid()}.sock"
            try:
                with socket.socket(socket.AF_UNIX) as probe:
                    probe.settimeout(0.2)
                    probe.connect(daemon_socket)
                    probe.sendall(b'{"health":true}\n')
                    reply = json.loads(probe.makefile("rb").readline(4096))
                    if reply.get("pickd_ready") is not True:
                        raise OSError("pickd models not ready")
            except (OSError, ValueError, AttributeError):
                out.append("7 ACT: pickd 집기 대기 서버 소켓 연결 실패 (pickd 탭)")
            if not self.act.server_is_ready():
                out.append("7 ACT: /act_pick 서버 없음 (detect 탭)")
            if not any(endpoint.node_name in ("act_handover", "pick_handover") for endpoint in
                       self.node.get_publishers_info_by_topic("/manipulation/handover_done")):
                out.append("7 ACT: 집기 결과 응답 노드 없음 (act_handover 탭)")
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--hold", type=float, default=3.0, help="이만큼 연속으로 준비돼야 함 [s]")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--require-act", action="store_true", help="ACT 집기 서버와 응답 노드도 확인")
    mode.add_argument("--camera-only", action="store_true", help="초기 팔 스캔 전에 잠깐 카메라 영상만 확인")
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("ready_check")
    r = Ready(node, require_act=a.require_act, camera_only=a.camera_only)
    t0 = time.monotonic()
    ok_since = None
    last_print = 0.0
    last = []
    while time.monotonic() - t0 < a.timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.monotonic() - t0 < 1.5:   # 처음 1.5 s 는 메시지를 모으기만
            continue
        last = r.missing()
        now = time.monotonic()
        if last:
            ok_since = None
            if now - last_print > 5.0:
                print(f"준비 기다리는 중 ({now - t0:.0f} s): " + " | ".join(last), flush=True)
                last_print = now
            continue
        ok_since = ok_since or now
        if now - ok_since >= a.hold:
            checks = "카메라" if a.camera_only else "제어·안전·카메라·탐지기·위치·미션"
            if a.require_act:
                checks += "·ACT"
            print(f"준비됨 ({now - t0:.1f} s): {checks} 모두 정상", flush=True)
            node.destroy_node()
            rclpy.shutdown()
            return 0
    print("준비 안 됨 (시간 초과): " + " | ".join(last or ["?"]), file=sys.stderr, flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 1


if __name__ == "__main__":
    sys.exit(main())
