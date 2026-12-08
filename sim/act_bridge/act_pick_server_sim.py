#!/usr/bin/env python3
"""Isaac 시뮬레이션용 act_pick_server (2026-12-07, sim/run.sh --act 가 띄움). tools/act_pick 은 고치지 않고
act_runner·act_pick_server 를 import 해 시뮬레이션에서 다른 것만 여기서 바꾼다.

  1) 관절 한계: act_runner.LIMITS 는 실물 pa22 값 (joint2 하한 -2.95, joint3 -1.75) → robot_description(URDF)
     한계 (joint2 -2.15, joint3 -0.9425) + joint_offset. clamp_check 가 학습 로봇 기준 값에 쓰므로 offset 을 더한다
  2) 시작·운반 자세: act_pick_server 의 start_pose_model · act_runner.CARRY_POSE 는 학습 로봇(팀 실물) 기준 →
     sim.start_pose_urdf · sim.carry_pose_urdf (URDF 기준) + joint_offset 으로 바꾼다 (sim/config/act_pick_sim.yaml)
  3) 대기: Isaac 은 실제 시간보다 느리게 돈다 (12-07 act_data 장면 /clock 실측 0.68 배). act_pick_server 는 궤적 시간만큼
     실제 시간으로 기다려, 앞 궤적이 아직 도는 중에 다음을 보내 Gate 가 "이전 arm 궤적 실행 중" 으로 거부한다
     → 궤적·그리퍼 대기를 시뮬레이션 시간(/clock, use_sim_time)으로
  4) GPU (8 GB): Lens-0 (약 4.2 GB) 는 집을 때만 띄우고 끝나면 끈다. 띄우기 전에 Ollama 에 올라 있는 VLM 을 내린다
     (실물 sim/real_act.sh 도 Ollama 를 내린 뒤 Lens 를 올림). ACT (약 0.4 GB) 는 계속 띄워 둔다

  python3 sim/act_bridge/act_pick_server_sim.py --ros-args --params-file sim/config/act_pick_sim.yaml \
    -p use_sim_time:=true -p ckpt:=<pretrained_model> -p log_dir:=<기록 폴더>
ACT_PY · LENS_PY: 직접 설치(native)는 ~/act_pick_env/env.bash, 컨테이너는 sim/act_bridge/act_py.sh · lens_py.sh (호스트 중계).
"""
import json
import os
import sys
import time
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "act_pick"))
import act_runner as ar  # noqa: E402
import act_pick_server as aps  # noqa: E402

import rclpy  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rcl_interfaces.srv import GetParameters  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://localhost:11434")
_Server = ar.Server


def urdf_limits(timeout=30.0):
    """robot_state_publisher 의 robot_description 에서 joint1~4 한계 {이름: (lower, upper)} (collect.py 와 같은 곳)."""
    node = rclpy.create_node("act_pick_sim_urdf")
    try:
        cli = node.create_client(GetParameters, "/robot_state_publisher/get_parameters")
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("robot_state_publisher 없음 (bringup 이 떠 있나? ROS_DOMAIN_ID?)")
        fut = cli.call_async(GetParameters.Request(names=["robot_description"]))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
        if fut.result() is None:
            raise RuntimeError("robot_description 을 받지 못함")
        xml = fut.result().values[0].string_value
    finally:
        node.destroy_node()
    lim = {}
    for j in ET.fromstring(xml).iter("joint"):
        el = j.find("limit")
        if j.get("name") in ar.JOINTS and el is not None:
            lim[j.get("name")] = (float(el.get("lower")), float(el.get("upper")))
    missing = [n for n in ar.JOINTS if n not in lim]
    if missing:
        raise RuntimeError(f"URDF 에 관절 한계 없음: {missing}")
    return lim


def unload_ollama():
    """Ollama 에 올라 있는 모델을 모두 내린다 (keep_alive 0). 내린 모델 이름 목록. Ollama 가 없으면 빈 목록."""
    try:
        with urllib.request.urlopen(OLLAMA_URL + "/api/ps", timeout=3) as r:
            names = [m["name"] for m in json.load(r).get("models", [])]
    except Exception:
        return []
    for n in names:
        req = urllib.request.Request(OLLAMA_URL + "/api/generate", data=json.dumps({"model": n, "keep_alive": 0}).encode(),
                                     headers={"Content-Type": "application/json"})
        try:
            urllib.request.urlopen(req, timeout=30).read()
        except Exception:
            pass
    for _ in range(50):  # GPU 에서 내려갈 때까지 (최대 10 s)
        try:
            with urllib.request.urlopen(OLLAMA_URL + "/api/ps", timeout=3) as r:
                if not json.load(r).get("models"):
                    break
        except Exception:
            break
        time.sleep(0.2)
    return names


class SimServer:
    """act_runner.Server 대신. Lens-0 (lens_server.py) 는 처음 ask 때 띄우고 release() 로 끈다. ACT 는 바로 띄운다."""

    def __init__(self, cmd, ready_timeout):
        self.cmd, self.ready_timeout = cmd, ready_timeout
        self.lazy = any("lens_server.py" in str(c) for c in cmd)
        self.s = None if self.lazy else _Server(cmd, ready_timeout)
        self.on_load = None  # (내린 Ollama 모델, 띄우는 데 걸린 s) 를 받는 함수 (노드가 기록)
        self.unload_vlm = True

    def ask(self, req):
        if self.s is None:
            t0 = time.monotonic()
            unloaded = unload_ollama() if self.unload_vlm else []
            self.s = _Server(self.cmd, self.ready_timeout)
            if self.on_load:
                self.on_load(unloaded, time.monotonic() - t0)
        return self.s.ask(req)

    def release(self):
        if self.lazy:
            self.close()

    def close(self):
        if self.s is not None:
            self.s.close()
            self.s = None


ar.Server = SimServer  # act_pick_server 가 ar.Server(...) 로 ACT·Lens 를 띄운다


class SimActPickServer(aps.ActPickServer):
    def __init__(self, limits):
        super().__init__()
        d = self.declare_parameter
        start_u = d("sim.start_pose_urdf", Parameter.Type.DOUBLE_ARRAY).value
        carry_u = d("sim.carry_pose_urdf", Parameter.Type.DOUBLE_ARRAY).value
        if not start_u or len(start_u) != 4 or not carry_u or len(carry_u) != 4:
            raise ValueError("sim.start_pose_urdf · sim.carry_pose_urdf (URDF 기준 joint1~4) 가 필요 (sim/config/act_pick_sim.yaml)")
        off = self.offset
        # 이후 계산은 모두 학습 로봇 기준 (act_pick_server.on_js 가 joint_states 에 offset 을 더함)
        self.start_pose = [u + o for u, o in zip(start_u, off)]
        ar.CARRY_POSE = [u + o for u, o in zip(carry_u, off)]
        ar.LIMITS = {n: (limits[n][0] + o, limits[n][1] + o) for n, o in zip(ar.JOINTS, off)}
        self.lens.unload_vlm = d("sim.unload_ollama", True).value
        self.lens.on_load = self.on_lens_load
        if not self.get_parameter("use_sim_time").value:
            self.get_logger().warn("use_sim_time=false: 궤적 대기가 실제 시간이라 Isaac 이 느리면 Gate 가 다음 궤적을 거부한다")
        self.get_logger().info(f"시뮬레이션: URDF 한계 {limits} (+offset), 시작 {self.start_pose}, 운반 {ar.CARRY_POSE}, "
                               f"Lens-0 는 집을 때만")
        self.log(event="sim_config", limits_urdf=limits, limits_model=ar.LIMITS, start_pose=self.start_pose,
                 carry_pose=ar.CARRY_POSE, offset=off)

    def on_lens_load(self, unloaded, secs):
        self.get_logger().info(f"Lens-0 띄움 {secs:.1f} s (내린 Ollama 모델: {unloaded or '없음'})")
        self.log(event="lens_load", seconds=round(secs, 2), ollama_unloaded=unloaded)

    def sim_sleep(self, sec):
        """시뮬레이션 시간으로 sec 초. /clock 이 멈추면 실제 시간 4 배 + 5 s 에서 그만 기다린다"""
        clk = self.get_clock()
        end = clk.now() + Duration(seconds=sec)
        wall_end = time.monotonic() + 4.0 * sec + 5.0
        while clk.now() < end and time.monotonic() < wall_end:
            time.sleep(0.02)

    def move_arm(self, points, dts):
        """act_pick_server.move_arm 과 같고 끝날 때까지 기다리는 시간만 시뮬레이션 시간"""
        tt, n0 = self.send_arm(points, dts)
        v, why = self.gate_verdict(n0)
        if v == "reject":
            return f"Gate 거부: {why}"
        self.sim_sleep(tt + 0.3)
        return None

    def gripper(self, target):
        """act_pick_server.gripper 와 같고 기다리는 시간만 시뮬레이션 시간"""
        target = min(max(target, self.grip_lo), self.grip_hi)
        now = self.get("js").get("gripper_left_joint")
        dur = max(1.5, abs(target - now) / 0.025)
        g = JointTrajectory()
        g.joint_names = ["gripper_left_joint"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(target)]
        aps.set_time_from_start(pt, dur)
        g.points = [pt]
        self.grip_pub.publish(g)
        self.sim_sleep(dur + 0.8)
        return self.get("js").get("gripper_left_joint")

    def execute(self, gh):
        try:
            return super().execute(gh)
        finally:
            self.lens.release()  # Lens-0 를 내려 GPU 를 VLM 에 돌려준다


def main():
    rclpy.init()
    node = SimActPickServer(urdf_limits())
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
