#!/usr/bin/env python3
"""미션 PICK 을 ACT 로 (2026-12-07). 사람 대신 ACT 가 "쥐여 주기" 에 답한다. 노트북에서 로봇 도메인으로 실행.

bringup 을 manual_grasp:=true 로 띄우면 arm_task_server 는 PICK 때 운반 자세로 그리퍼를 열고
/manipulation/handover_request = "waiting" 을 낸 뒤 팔에 명령 없이 /manipulation/handover_done 을 기다린다
(arm_task_server.cpp done_manual). 이 노드가 그때:
  1) /mission/status 의 target_class 로 /act_pick (act_pick_server.py) 를 부른다
     — 시작 자세 → Lens-0 → 조준 → 그리퍼 열기 → ACT → 닫기 → 운반 자세
  2) 결과가 잡음(success)이면 handover_done = true, 아니면 false (--human-fallback 이면 false 대신 사람 handover.py 에 맡김)
  3) 기다림이 "idle" 로 끝나면 (미션 취소·시간 초과) 진행 중 ACT 를 취소한다
그 뒤 그리퍼 닫기·빈손 판정·수거함 이동·놓기는 미션 그대로.

단계마다 걸린 시간을 찍고 ~/lv3_runs/act_handover/<시각>.jsonl 에 남긴다 (지연 분석).

  source ~/act_pick_env/env.bash
  python3 tools/act_pick/act_pick_server.py --ros-args --params-file tools/act_pick/cfg/act_pick_papimon.yaml   # 다른 터미널
  python3 tools/act_pick/act_handover.py [--human-fallback]
"""
import argparse
import json
import os
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from recycle_interfaces.action import ActPick
from recycle_interfaces.msg import MissionStatus

KOREAN = {'can': '캔', 'pet': '페트병', 'carton': '종이팩'}


class ActHandover(Node):
    def __init__(self, human_fallback, log_path):
        super().__init__('act_handover')
        self.human_fallback = human_fallback
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.done_pub = self.create_publisher(Bool, '/manipulation/handover_done', 5)
        self.create_subscription(String, '/manipulation/handover_request', self.on_request, latched)
        self.create_subscription(MissionStatus, '/mission/status', self.on_status, 10)
        self.client = ActionClient(self, ActPick, '/act_pick')
        self.target, self.run_id = '', ''
        self.target_geometry = None
        self.state = 'idle'          # 받은 마지막 요청
        self.goal = None             # 진행 중 ACT goal handle
        self.t_req = self.t_stage = 0.0
        self.stage = ''
        self.wait_target_until = None  # 기다림을 받았는데 대상 종류를 아직 모름 → 이때까지 /mission/status 를 기다림
        self.create_timer(0.2, self.retry_start)
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        self.log_f = open(log_path, 'a')
        self.get_logger().info(f'ACT 집기 대기 (/manipulation/handover_request → /act_pick). 기록 {log_path}'
                               + (' · 실패하면 사람에게 맡김' if human_fallback else ''))

    def log(self, **kw):
        kw = dict(t=round(time.time(), 3), run_id=self.run_id, target=self.target, **kw)
        self.log_f.write(json.dumps(kw, ensure_ascii=False) + '\n')
        self.log_f.flush()

    def on_status(self, m):
        self.target, self.run_id = m.target_class, m.run_id
        self.target_geometry = m.target_geometry if m.run_active and m.task == 'Pick' else None

    def on_request(self, m):
        prev, self.state = self.state, m.data
        if m.data == 'waiting' and prev != 'waiting':
            self.start()
        elif m.data != 'waiting' and self.goal is not None:
            self.get_logger().warning('기다림이 끝남 (미션 취소·시간 초과) → ACT 취소')
            self.log(event='cancel_by_mission')
            self.goal.cancel_goal_async()

    def retry_start(self):
        if self.wait_target_until is None:
            return
        if self.state != 'waiting':
            self.wait_target_until = None
        elif self.target in KOREAN or time.time() > self.wait_target_until:
            self.wait_target_until = None
            self.start(retry=True)

    def start(self, retry=False):
        cls = self.target
        if not retry:
            self.t_req = time.time()
        if cls not in KOREAN:
            if not retry:  # /mission/status 가 아직 안 왔을 수 있다 (늦게 뜸·Wi-Fi). 5 s 기다림
                self.get_logger().warning(f'대상 종류를 아직 모름 (target_class={cls!r}) — /mission/status 를 5 s 기다림')
                self.wait_target_until = time.time() + 5.0
                return
            self.get_logger().error(f'대상 종류를 모름 (/mission/status target_class={cls!r}) → 포기')
            self.log(event='no_target')
            return self.answer(False, '대상 종류 모름')
        if not self.client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/act_pick 서버 없음 (act_pick_server.py 가 떠 있나?)')
            self.log(event='no_server')
            return self.answer(False, '/act_pick 없음')
        goal = ActPick.Goal(class_name=cls, command=f'{KOREAN[cls]}을 집어')
        if self.target_geometry is not None and self.target_geometry.class_name == cls:
            goal.target_geometry = self.target_geometry
        self.get_logger().info(f'▶ ACT 집기 시작: {KOREAN[cls]} ({cls})')
        self.log(event='start', cls=cls)
        self.stage, self.t_stage = '', time.time()
        fut = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        fut.add_done_callback(self.on_accepted)

    def on_feedback(self, fb):
        st = fb.feedback.stage
        if st != self.stage:
            now = time.time()
            if self.stage:
                self.get_logger().info(f'  {self.stage} {now - self.t_stage:.1f} s')
                self.log(event='stage', stage=self.stage, seconds=round(now - self.t_stage, 2))
            self.stage, self.t_stage = st, now

    def on_accepted(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().error('/act_pick 가 goal 을 거부')
            self.log(event='rejected')
            return self.answer(False, 'ACT goal 거부')
        self.goal = gh
        gh.get_result_async().add_done_callback(self.on_result)

    def on_result(self, fut):
        r = fut.result().result
        self.goal = None
        now = time.time()
        if self.stage:
            self.log(event='stage', stage=self.stage, seconds=round(now - self.t_stage, 2))
        total = now - self.t_req
        self.get_logger().info(f'■ ACT 결과: {"잡음" if r.success else "못 잡음"} ({total:.1f} s) — {r.message}'
                               f' (그리퍼 {r.gripper_position:.4f})')
        self.log(event='result', success=bool(r.success), holding=bool(r.holding), message=r.message,
                 gripper=r.gripper_position, seconds=round(total, 2))
        if self.state != 'waiting':
            self.get_logger().warning('미션이 이미 기다림을 끝냄 → 답하지 않음')
            return
        if r.success or not self.human_fallback:
            self.answer(bool(r.success), r.message)
        else:
            self.get_logger().warning('ACT 실패 → 사람이 쥐여 주세요 (handover.py 에서 Enter, 포기는 n)')

    def answer(self, ok, why):
        self.done_pub.publish(Bool(data=ok))
        self.get_logger().info(f'handover_done = {ok} ({why})')
        self.log(event='answer', ok=ok, why=why)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--human-fallback', action='store_true', help='ACT 가 못 잡으면 포기 대신 사람 handover.py 에 맡김')
    ap.add_argument('--log', default=os.path.expanduser(time.strftime('~/lv3_runs/act_handover/%Y%m%d-%H%M%S.jsonl')))
    a = ap.parse_args()
    rclpy.init()
    node = ActHandover(a.human_fallback, a.log)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.goal is not None:
            node.goal.cancel_goal_async()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
