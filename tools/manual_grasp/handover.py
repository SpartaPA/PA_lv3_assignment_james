#!/usr/bin/env python3
"""수동 집기 확인 창 (VLA 개발 중 실물 연습, 2026-12-05).

arm_task_server 를 manual_grasp:=true 로 띄우면 PICK 때 팔을 운반 자세로 올리고 그리퍼를 연 뒤
/manipulation/handover_request = "waiting" 을 낸다. 이 창이 그때 무엇을 쥐여 줄지(/mission/status 의 target_class)
알려 주고, Enter 를 누르면 /manipulation/handover_done = true (쥐여 줌), n + Enter 면 false (포기) 를 보낸다.

  ROS_DOMAIN_ID=<로봇 도메인> python3 tools/manual_grasp/handover.py
"""
import select
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

KOREAN = {'can': '캔', 'pet': '페트병', 'carton': '종이팩'}


class Handover(Node):
    def __init__(self):
        super().__init__('manual_grasp_handover')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.waiting = False
        self.target = ''
        self.pub = self.create_publisher(Bool, '/manipulation/handover_done', 5)
        self.create_subscription(String, '/manipulation/handover_request', self.on_request, latched)
        try:
            from recycle_interfaces.msg import MissionStatus
            self.create_subscription(MissionStatus, '/mission/status', self.on_status, 10)
        except ImportError:
            print('(recycle_interfaces 없음 — 무엇을 쥐여 줄지는 표시하지 않음)')

    def on_status(self, msg):
        self.target = msg.target_class

    def on_request(self, msg):
        was = self.waiting
        self.waiting = msg.data == 'waiting'
        if self.waiting and not was:
            what = KOREAN.get(self.target, self.target or '물건')
            print(f'\a\n>>> 그리퍼에 [{what}] 을(를) 쥐여 주세요. 다 됐으면 Enter, 포기는 n + Enter', flush=True)
        elif was and not self.waiting:
            print('(기다림 끝)', flush=True)

    def answer(self, line):
        if not self.waiting:
            print('(지금은 기다리는 중이 아님 — 무시)', flush=True)
            return
        ok = line.strip().lower() not in ('n', 'no', '아니')
        self.pub.publish(Bool(data=ok))
        print('쥐여 줌 → 그리퍼 닫기' if ok else '포기 → 집기 실패로 처리', flush=True)


def main():
    rclpy.init()
    node = Handover()
    print('수동 집기 확인 창: 로봇이 그리퍼를 열고 기다리면 알려 줍니다 (Ctrl+C 로 끝)', flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if not line:
                    break
                node.answer(line)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
