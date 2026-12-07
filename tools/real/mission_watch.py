#!/usr/bin/env python3
"""미션 흐름 한 줄 기록 (2026-12-07). 노트북에서 로봇 도메인으로 띄운다.

상태 토픽을 받아 "바뀐 것만" 시각과 함께 한 줄씩 찍고 ~/lv3_runs/watch/<시각>.log 에도 남긴다.
  mission   /mission/status   state · task · action · target · cycle · 성공/실패 · message
  control   /control/status   진행 goal·단계, 거부(사유), E-stop, odom/scan 신선도, 쥠
  safety    /safety/status    E-stop latch, heartbeat, 마지막 거부 사유
  지도      /perception/object_map   확정 물체 종류별 수 (바뀔 때)
  부저      /recycle/buzzer   울린 값
  ACT       /manipulation/handover_request   waiting/idle (집기 기다림)
그리고 1 초마다 /mission/status·/control/status 가 2 s 넘게 안 오면 "끊김" 을 찍는다 (Wi-Fi·노드 죽음).

  python3 tools/real/mission_watch.py
"""
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String, UInt8

from recycle_interfaces.msg import ControlStatus, DetectedObjectArray, MissionStatus, SafetyStatus

BEEP = {0: '내려감', 1: '올라감', 3: 'ERROR'}


class MissionWatch(Node):
    def __init__(self, path):
        super().__init__('mission_watch')
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.f = open(path, 'a')
        self.prev = {}
        self.seen = {}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MissionStatus, '/mission/status', self.on_mission, 10)
        self.create_subscription(ControlStatus, '/control/status', self.on_control, 10)
        self.create_subscription(SafetyStatus, '/safety/status', self.on_safety, 10)
        self.create_subscription(DetectedObjectArray, '/perception/object_map', self.on_map, latched)
        self.create_subscription(UInt8, '/recycle/buzzer', self.on_beep, 10)
        self.create_subscription(String, '/manipulation/handover_request', self.on_handover, latched)
        self.create_timer(1.0, self.check_alive)
        self.out(f'기록 {path}')

    def out(self, text):
        line = f'{time.strftime("%H:%M:%S")}.{int(time.time() * 10) % 10} {text}'
        print(line, flush=True)
        self.f.write(line + '\n')
        self.f.flush()

    def changed(self, key, value, text):
        self.seen[key.split(':')[0]] = time.time()
        if self.prev.get(key) != value:
            self.prev[key] = value
            self.out(text)

    def on_mission(self, m):
        v = (m.state, m.task, m.action, m.target_class, m.drive_target, m.cycle, m.succeeded, m.failed, m.run_outcome)
        self.changed('mission', v, f'[미션] {m.state} / {m.task or "-"} / {m.action or "-"}'
                     f'{" → " + m.drive_target if m.drive_target else ""}  대상 {m.target_class or "-"}'
                     f'  사이클 {m.cycle} 성공 {m.succeeded} 실패 {m.failed}'
                     f'{"  결과 " + m.run_outcome if m.run_outcome else ""}  | {m.message}')

    def on_control(self, c):
        self.changed('control', (c.active_goal, c.active_step, c.holding),
                     f'[제어] goal {c.active_goal or "-"} / {c.active_step or "-"}  쥠 {c.holding}')
        self.changed('control:health', (c.odom_ok, c.scan_ok, c.arm_ready, c.mission_alive, c.heartbeat_active,
                                        c.estop_latched),
                     f'[제어] odom {"ok" if c.odom_ok else "끊김"} scan {"ok" if c.scan_ok else "끊김"} '
                     f'팔 {"ok" if c.arm_ready else "없음"} 미션생존 {c.mission_alive} heartbeat {c.heartbeat_active}'
                     f'{"  E-STOP" if c.estop_latched else ""}')
        self.changed('control:reject', c.reject_count,
                     f'[제어] 거부 #{c.reject_count}: {c.last_reject_action} [{c.last_reject_code}] {c.last_reject_reason}')

    def on_safety(self, s):
        self.changed('safety', (s.estop_latched, s.heartbeat_ok, s.joint_state_ok, s.last_reason),
                     f'[안전] E-stop {s.estop_latched} heartbeat {"ok" if s.heartbeat_ok else "끊김"}'
                     f'{"(필수)" if s.heartbeat_required else ""} 관절 {"ok" if s.joint_state_ok else "끊김"}'
                     f'  마지막: {s.last_reason}')

    def on_map(self, m):
        count = {}
        for o in m.objects:
            count[o.class_name] = count.get(o.class_name, 0) + 1
        pts = ', '.join(f'{o.class_name}({o.position.x:.2f},{o.position.y:.2f})' for o in m.objects)
        self.changed('map', tuple(sorted(count.items())),
                     f'[지도] 확정 {len(m.objects)} 개 {dict(sorted(count.items()))}  {m.header.frame_id}: {pts}')

    def on_beep(self, b):
        self.out(f'[부저] {b.data} {BEEP.get(b.data, "?")}')

    def on_handover(self, m):
        self.changed('handover', m.data, f'[집기] handover_request = {m.data}')

    def check_alive(self):
        now = time.time()
        for key in ('mission', 'control'):
            t = self.seen.get(key)
            stale = t is not None and now - t > 2.0
            if self.prev.get(key + ':stale') != stale:
                self.prev[key + ':stale'] = stale
                if stale:
                    self.out(f'[경고] /{key}/status 가 {now - t:.1f} s 째 안 옴 (Wi-Fi·노드 확인)')
                elif t is not None:
                    self.out(f'[알림] /{key}/status 다시 옴')


def main():
    rclpy.init()
    node = MissionWatch(os.path.expanduser(time.strftime('~/lv3_runs/watch/%Y%m%d-%H%M%S.log')))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
