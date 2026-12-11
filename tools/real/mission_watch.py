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
import glob
import json
import os
import math
import re
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String, UInt8

from recycle_interfaces.msg import ControlStatus, DetectedObjectArray, MissionStatus, SafetyStatus

BEEP = {0: '내려감', 1: '올라감', 3: 'ERROR'}
KOREAN = {'can': '캔', 'pet': '페트병', 'carton': '종이팩'}
HOME = os.path.expanduser('~')
REPO = os.path.join(HOME, 'PA_lv3_assignment_james')
PICK_ROBOT = os.path.join(REPO, 'tools/act_pick_pa22/pick_robot.sh')
ACT_RUN_ROOTS = [os.path.join(REPO, 'tools/act_pick_pa22/act_runs'), os.path.join(REPO, 'tools/act_pick/act_runs')]
HANDOVER_LOG_DIR = os.path.join(HOME, 'lv3_runs/pick_handover')
LOG_ROOT = os.path.join(HOME, 'lv3_runs')

# 터미널 색 (파일 기록에는 색 코드를 넣지 않는다). NO_COLOR=1 이면 끔
USE_COLOR = sys.stdout.isatty() and not os.environ.get('NO_COLOR')
ANSI = {'red': '\033[1;31m', 'yellow': '\033[33m', 'green': '\033[32m', 'cyan': '\033[36m', 'blue': '\033[34m',
        'magenta': '\033[35m', 'vlm': '\033[1;95m', 'dim': '\033[2m', 'bold': '\033[1m', 'reset': '\033[0m'}


PROBLEM_RE = re.compile(r'실패|fail|HOLD\(|막힘|못 움직임|다시 계획|wrong_class|target_far|REAPPROACH|unreachable|NO reachable|Nav2 code|전방 장애물|양쪽 다 벽|시간 초과|ERROR|Retry|빈손|거부|끊김|timeout|reject', re.I)


def level_color(text):
    """한 줄의 색: 오류=빨강, 경고·안전=노랑, 정상=초록, 집기(ACT)=자주, VLM=밝은 자주, 이미지=파랑, 제어=청록, 지도=흐리게"""
    if '[경고]' in text or '[오류]' in text or 'E-STOP' in text or '거부 #' in text or '끊김' in text:
        return 'red'
    if '[문제]' in text:
        return 'red'
    if '[그리퍼]' in text:
        return 'yellow'
    if '[알림]' in text:
        return 'green'
    if '[VLM' in text:
        return 'vlm'
    if '[ACT' in text or '[집기]' in text:
        return 'magenta'
    if '[이미지]' in text:
        return 'blue'
    if '[안전]' in text:
        return 'yellow'
    if '[제어]' in text:
        return 'cyan'
    if '[지도]' in text:
        return 'dim'
    if '[기록]' in text:
        return 'dim'
    if '[미션]' in text:
        if re.search(r'결과 (fail|aborted|no_target|hold|unconfirmed|cycle_limit|node_shutdown)', text):
            return 'red'
        if '결과 success' in text:
            return 'green'
        return 'bold'
    return None


def ik_switch_value():
    """집기 실행기가 쓸 --ik-switch (pick_robot.sh 의 ARGS)"""
    try:
        m = re.search(r'--ik-switch\s+([0-9.]+)', open(PICK_ROBOT).read())
        return m.group(1) if m else '?'
    except OSError:
        return '?'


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
        self.target, self.run_id = '', ''
        self.last_instruction = ''
        self.img_seen = set()
        self.jl_pos = {}
        self.create_subscription(String, '/mission/run_log', self.on_run_log, 50)
        from rcl_interfaces.msg import Log
        from sensor_msgs.msg import JointState
        self.create_subscription(Log, '/rosout', self.on_rosout, 100)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.grip_last = (None, None, 0.0)
        self.rosout_seen = {}
        self.scan_images(initial=True)
        self.tail_handover_log(initial=True)
        self.create_timer(1.0, self.scan_images)
        self.create_timer(1.0, self.tail_handover_log)
        self.out(f'기록 {path}')

    def out(self, text):
        line = f'{time.strftime("%H:%M:%S")}.{int(time.time() * 10) % 10} {text}'
        color = level_color(text) if USE_COLOR else None
        print(f'{ANSI[color]}{line}{ANSI["reset"]}' if color else line, flush=True)
        self.f.write(line + '\n')
        self.f.flush()
        if PROBLEM_RE.search(text) and '[기록]' not in text:  # 문제·실패 한 줄 모음 (디버그용 <시각>.problems.log)
            with open(self.f.name.replace('.log', '.problems.log'), 'a') as pf:
                pf.write(line + '\n')

    def changed(self, key, value, text):
        self.seen[key.split(':')[0]] = time.time()
        if self.prev.get(key) != value:
            self.prev[key] = value
            self.out(text)

    def on_mission(self, m):
        self.target, self.run_id = m.target_class, m.run_id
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
        pts = ', '.join(f'{o.class_name}({o.position.x:.2f},{o.position.y:.2f})' + (f' 장축{o.length_m * 100:.0f}cm/{math.degrees(o.axis_yaw_rad):.0f}°' if o.length_m > 0 else ' 장축없음') for o in m.objects)
        self.changed('map', tuple(sorted(count.items())) + tuple(round(o.length_m, 1) for o in m.objects),
                     f'[지도] 확정 {len(m.objects)} 개 {dict(sorted(count.items()))}  {m.header.frame_id}: {pts}')

    def on_beep(self, b):
        self.out(f'[부저] {b.data} {BEEP.get(b.data, "?")}')

    def on_handover(self, m):
        self.changed('handover', m.data, f'[집기] handover_request = {m.data}')
        if m.data == 'waiting':
            cls = self.target
            self.out(f'[ACT 입력] 명령="{KOREAN.get(cls, cls or "?")}을 집어" class={cls or "?"} '
                     f'(pick_robot.sh, --ik-switch {ik_switch_value()})')

    def on_rosout(self, m):
        """노드 로그: WARN 이상은 모두, INFO 는 경로·재계획·재측정·장축 관련만 (제어 노드 로그가 파일에 안 남아서)"""
        if m.name == 'controller_manager' or not re.search(r'mission|control|perception|safety|drive|pick|nav', m.name, re.I):
            return
        now = time.time()  # 같은 메시지는 10 s 에 한 번만
        if now - self.rosout_seen.get(m.msg[:60], 0) < 10:
            return
        self.rosout_seen[m.msg[:60]] = now
        key = re.search(r'전역 경로|다시 계획|재측정|장축|비켜|못 움직임|Gate busy|재접근', m.msg)
        if m.level >= 40:
            self.out(f'[오류] {m.name}: {m.msg[:200]}')
        elif m.level >= 30:
            self.out(f'[경고] {m.name}: {m.msg[:200]}')
        elif key:
            self.out(f'[제어] {m.name}: {m.msg[:200]}')

    def on_joints(self, m):
        """그리퍼 위치·부하(effort): 쥐었는지 빈손인지 바로 보려고. 위치가 0.002 이상 변하거나 부하가 크게 변할 때, 1 s 에 한 번"""
        if 'gripper_left_joint' not in m.name:
            return
        i = m.name.index('gripper_left_joint')
        pos = m.position[i] if i < len(m.position) else None
        eff = m.effort[i] if i < len(m.effort) else None
        lp, le, lt = self.grip_last
        if time.time() - lt < 1.0 or pos is None:
            return
        if lp is None or abs(pos - lp) > 0.002 or (eff is not None and le is not None and abs(eff - le) > 0.05) or (lp is None):
            self.grip_last = (pos, eff, time.time())
            self.out(f'[그리퍼] 위치 {pos:.4f}  부하 {"없음" if eff is None else f"{eff:.3f}"}')

    def on_run_log(self, m):
        """/mission/run_log 한 줄 (JSON). VLM 입력·출력(자연어 지시문 그대로), 회차·사이클 요약"""
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        t = d.get('type')
        text = d.get('instruction_text') or (d.get('instruction') if isinstance(d.get('instruction'), str) else '')
        if text and text != self.last_instruction:
            self.last_instruction = text
            self.out(f'[기록] 지시문 "{text}"')
        if t == 'vlm_select':
            self.out(f'[VLM 입력] 지시문="{d.get("instruction", "")}" 요청 {d.get("requested")} '
                     f'후보 {d.get("candidates_kept")}/{d.get("candidates_in")}  모델 {d.get("model")}')
            self.out(f'[VLM 출력] 판정 {d.get("vlm_verdict")} id {d.get("vlm_id")}  사유 {d.get("vlm_reason")}  '
                     f'원문 {str(d.get("raw_output"))[:200]}')
        elif t in ('cycle', 'intervention', 'mission_end', 'run_start', 'run_end'):
            keep = {k: d[k] for k in ('run_id', 'run_kind', 'outcome', 'reason', 'cycle', 'target_class', 'fail_stage',
                                      'duration_s', 'succeeded', 'failed') if k in d}
            self.out(f'[기록] {t} {keep}')

    def scan_images(self, initial=False):
        """새로 생긴 이미지 파일 (집기: Lens·ACT 실행 폴더, VLM: 회차 폴더/vlm) 을 경로와 함께 알린다"""
        dirs = []
        for root in ACT_RUN_ROOTS:
            runs = sorted(glob.glob(os.path.join(root, '*')))
            if runs:
                dirs.append(('ACT·Lens', runs[-1]))
        if self.run_id:
            dirs.append(('VLM 입력', os.path.join(LOG_ROOT, self.run_id, 'vlm')))
        new = []
        for label, d in dirs:
            for path in sorted(glob.glob(os.path.join(d, '*.jpg')) + glob.glob(os.path.join(d, '*.png'))):
                if path not in self.img_seen:
                    self.img_seen.add(path)
                    new.append((label, path))
        if initial:
            return
        for label, path in new[:8]:
            try:
                kb = os.path.getsize(path) / 1024
            except OSError:
                kb = 0
            self.out(f'[이미지] {label} {os.path.basename(path)} ({kb:.0f} KB)  {path}')
        if len(new) > 8:
            self.out(f'[이미지] … 외 {len(new) - 8} 개 더 생김')

    def tail_handover_log(self, initial=False):
        """집기 응답기 기록(~/lv3_runs/pick_handover/*.jsonl) 의 새 줄 = ACT 에 넣은 명령과 결과"""
        files = sorted(glob.glob(os.path.join(HANDOVER_LOG_DIR, '*.jsonl')))
        if not files:
            return
        path = files[-1]
        size = os.path.getsize(path)
        if path not in self.jl_pos:
            self.jl_pos[path] = size if initial else 0
        if initial:
            return
        if size <= self.jl_pos[path]:
            return
        with open(path) as f:
            f.seek(self.jl_pos[path])
            chunk = f.read()
        self.jl_pos[path] = size
        for line in chunk.splitlines():
            if line.strip():
                self.out(f'[ACT 기록] {line.strip()[:230]}')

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
