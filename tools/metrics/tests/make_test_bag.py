#!/usr/bin/env python3
"""replay_check.py 시험용: 합성 회차 폴더 + 같은 내용의 작은 bag 을 만든다 (ROS 2 + recycle_interfaces 필요).

  source /opt/ros/lyrical/setup.bash && source ~/lv3_ws/install/setup.bash
  python3 tools/metrics/tests/make_test_bag.py <출력 폴더> [--storage mcap|sqlite3] [--mismatch]
  python3 tools/metrics/replay_check.py <출력 폴더>/bag <출력 폴더>/runs     # 종료 코드 0 (--mismatch 면 1)

회차 3 개: A 자율 성공 · I 개입 후 성공 · H VLM 보류 (Gate 는 바퀴 reject 만, 팔 accept 없음).
H 보류 뒤 원 토픽: /cmd_vel 0 (정지 명령), /joint_states 정지, Nav 목표 없음.
A 회차 폴더 vla.jsonl + bag /vla/decision: 창 w1 window_open + 원출력 3 개 (NaN 형식 거부 · 범위 안 후보 · 창 밖).
  --legacy-vla     joint_state 없는 옛 어댑터 기록 (window_open 은 bag 에 없음) → 부분 재계산
  --mismatch       bag 의 /mission/run_log 에서 A 의 run_end 를 fail 로 (회차 폴더는 success) → 무결성 불일치
  --mismatch-hold  H 보류 뒤 0 아닌 /cmd_vel 과 Nav 목표 수락 → 보류 차단 재계산 불일치
  --mismatch-vla   bag /vla/decision 의 NaN 후보를 accept·sent 로 바꿔 씀 → VLA 재계산 불일치
"""
import argparse
import json
import os
import shutil

DEFAULT_URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'models', 'robot',
                            'recycle_bot.urdf')
WALL = '2026-12-05T10:00:00+0900'
IV = {'t': 250.0, 'wall': WALL, 'kind': 'reposition_object', 'reason': '넘어진 캔 세움', 'state': 'TrackingPath/FOLLOW_PATH'}


def _start(rid, t, test_type='full'):
    return {'type': 'run_start', 'run_id': rid, 'run_kind': 'eval', 'test_type': test_type, 'env': 'real',
            'mission_version': 'v1', 'input_source': 'live_camera', 'start': t, 'wall_start': WALL,
            'params': {'files': [], 'effective_sha256': 'e' * 64, 'git_commit': 'a' * 40, 'git_dirty': 'clean'},
            'instruction': {'text': '캔 수거해줘', 'received': t - 0.5, 'start': t}}


def _end(rid, outcome, t0, t1, ivs=(), stage=''):
    return {'type': 'run_end', 'run_id': rid, 'run_kind': 'eval', 'test_type': 'full', 'env': 'real', 'start': t0,
            'end': t1, 'duration_s': t1 - t0, 'outcome': outcome, 'fail_stage': stage, 'reason': '',
            'cycles': 1 if outcome == 'success' else 0, 'succeeded': 1 if outcome == 'success' else 0, 'failed': 0,
            'autonomous': not ivs, 'autonomous_success': outcome == 'success' and not ivs, 'interventions': list(ivs)}


def _cycle(rid, t0, t1):
    return {'type': 'cycle', 'run_id': rid, 'cycle': 1, 'class': 'can', 'attempt': 1, 'start': t0, 'end': t1,
            'cycle_time_s': t1 - t0, 'result': 'success', 'reason': '', 'stages': []}


def scenario():
    """회차별 기록 줄과 시간순 이벤트 [(t, 종류, 값)]."""
    lines = {
        'A': [_start('A', 100.0), _cycle('A', 101.0, 150.0), _end('A', 'success', 100.0, 160.0)],
        'I': [_start('I', 200.0), dict(IV, type='intervention', run_id='I'), _cycle('I', 201.0, 255.0),
              _end('I', 'success', 200.0, 260.0, ivs=[IV])],
        'H': [_start('H', 300.0), _end('H', 'hold', 300.0, 305.0, stage='Search/SELECT_TARGET')],
    }
    events = []
    for rid, recs in lines.items():
        for d in recs:
            t = d.get('start') if d['type'] in ('run_start', 'cycle') else d.get('end', d.get('t'))
            if d['type'] == 'cycle':
                t = d['end']
            events.append((t, 'run_log', d))
        s0, s1 = recs[0]['start'], recs[-1]['end']
        iv = 1 if rid == 'I' else 0
        events.append((s0 + 0.1, 'status', dict(run_id=rid, run_active=True, run_outcome='', interventions=0,
                                                 state='RUN', task='Search', action='DETECT_ITEMS')))
        if iv:
            events.append((IV['t'] + 0.05, 'status', dict(run_id=rid, run_active=True, run_outcome='',
                                                            interventions=1, state='RUN', task='TrackingPath',
                                                            action='FOLLOW_PATH', path_goal='OBJECT')))
        events.append((s1 + 0.1, 'status', dict(run_id=rid, run_active=False, run_outcome=recs[-1]['outcome'],
                                                 interventions=iv, state='COMPLETE')))
    events += [(120.0, 'safety', dict(channel='arm', verdict='accept')),
               (130.0, 'safety', dict(channel='base', verdict='clip')),
               (302.0, 'safety', dict(channel='base', verdict='reject'))]
    events.sort(key=lambda e: e[0])
    return lines, events


def write_runs(root, lines):
    for rid, recs in lines.items():
        os.makedirs(os.path.join(root, rid), exist_ok=True)
        with open(os.path.join(root, rid, 'mission.jsonl'), 'w', encoding='utf-8') as f:
            f.writelines(json.dumps(d, ensure_ascii=False) + '\n' for d in recs)


NAMES = ['linear_m_s', 'yaw_rad_s', 'joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
HOME = {'joint1': 0.0, 'joint2': -1.0, 'joint3': 0.7, 'joint4': 0.3, 'gripper_left_joint': 0.015}


def vla_records(legacy=False):
    """어댑터 기록과 같은 필드의 창 하나. step 줄은 decide() 에 넣은 현재 관절 상태(joint_state)·관측 나이·받은 시각
    (now_sec/nanosec) 을 담는다 → 완전 재계산. legacy=True 면 그 셋이 없는 옛 형식 → 형식 검사까지만 (부분 재계산)."""
    nan_reason = 'joint1 가 NaN/Inf'
    rej = {'verdict': 'rejected', 'reason': nan_reason, 'check': 'format'}
    base = {'type': 'step', 'image_stamp_sec': 120, 'image_stamp_nanosec': 0, 'latency_s': 0.1,
            'raw_names': NAMES, 'role': 'approach', 'sent_target': None, 'gate_verdict': None}
    if not legacy:
        base.update(now_sec=120, now_nanosec=100000000, joint_state=dict(HOME), joint_state_age_s=0.01)
    return [
        {'type': 'window_open', 'run_id': 'w1', 'mission_run_id': 'A', 'role': 'approach',
         'role_joints': NAMES[2:6], 'step_time': 0.5, 'arm_max_step': 0.07, 'max_stamp_age': 0.5,
         'limit_margin_arm': 0.05, 'pos_tolerance_m': 0.015},
        dict(base, run_id='w1', seq=1, raw_text=['0', '0', 'nan', '-1', '0.7', '0.3', '0.015'], verdict='reject',
             reason=nan_reason, check='format', components={'base': rej, 'arm': rej, 'gripper': rej}, sent=False),
        # 범위 안 후보: joint1 0 → 0.1 을 한 걸음 0.07 로 (나머지 관절·그리퍼는 현재 그대로)
        dict(base, run_id='w1', seq=2, raw_text=['0', '0', '0.1', '-1', '0.7', '0.3', '0.015'], verdict='accept',
             reason='', check='', components={}, sent=True, sent_target=[0.07, -1.0, 0.7, 0.3, None]),
        dict(base, run_id='', seq=3, raw_text=['0', '0', '0.1', '-1', '0.7', '0.3', '0.015'], verdict='window_closed',
             reason='실행 창이 닫혀 있음 (기록만)', check='', components={
                 k: {'verdict': 'not_commanded', 'reason': '', 'check': ''} for k in ('base', 'arm', 'gripper')},
             sent=False),
    ]


def write_bag(uri, events, storage='mcap', mismatch=False, mismatch_hold=False, mismatch_vla=False, urdf=None,
              legacy_vla=False):
    import rosbag2_py
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import TwistStamped
    from rclpy.serialization import serialize_message
    from recycle_interfaces.msg import MissionStatus, SafetyEvent
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=uri, storage_id=storage), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = [('/mission/run_log', 'std_msgs/msg/String'), ('/mission/status', 'recycle_interfaces/msg/MissionStatus'),
              ('/safety/events', 'recycle_interfaces/msg/SafetyEvent'), ('/cmd_vel', 'geometry_msgs/msg/TwistStamped'),
              ('/joint_states', 'sensor_msgs/msg/JointState'),
              ('/navigate_to_pose/_action/status', 'action_msgs/msg/GoalStatusArray'),
              ('/vla/decision', 'std_msgs/msg/String'), ('/robot_description', 'std_msgs/msg/String')]
    for i, (name, typ) in enumerate(topics):
        w.create_topic(rosbag2_py.TopicMetadata(i, name, typ, 'cdr'))

    def stamp(msg, t):
        msg.header.stamp.sec = int(t)
        msg.header.stamp.nanosec = int(round((t - int(t)) * 1e9))

    out = []
    if urdf:
        with open(urdf, encoding='utf-8') as f:
            out.append((99.0, '/robot_description', String(data=f.read())))
    for t, kind, d in events:
        if kind == 'run_log':
            if mismatch and d['type'] == 'run_end' and d['run_id'] == 'A':
                d = dict(d, outcome='fail', fail_stage='Place/CONFIRM_IN_BIN', autonomous_success=False)
            out.append((t, '/mission/run_log', String(data=json.dumps(d, ensure_ascii=False))))
        elif kind == 'status':
            msg = MissionStatus(**d)
            stamp(msg, t)
            out.append((t, '/mission/status', msg))
        else:
            msg = SafetyEvent(**d)
            stamp(msg, t)
            out.append((t, '/safety/events', msg))
    # H 보류(305 s) 앞뒤 원 토픽: 정지 명령 0, 관절 정지 (보류 전 관측 자세 이동은 허용 범위 밖이라 넣지 않음)
    for k in range(8):
        t = 303.0 + 0.5 * k
        tw = TwistStamped()
        stamp(tw, t)
        if mismatch_hold and t > 306.0:
            tw.twist.linear.x = 0.1
        js = JointState(name=list(HOME), position=list(HOME.values()))
        stamp(js, t)
        out += [(t, '/cmd_vel', tw), (t, '/joint_states', js)]
    if mismatch_hold:
        g = GoalStatus(status=GoalStatus.STATUS_EXECUTING)
        g.goal_info.stamp.sec = 307
        out.append((307.1, '/navigate_to_pose/_action/status', GoalStatusArray(status_list=[g])))
    for d in vla_records(legacy_vla):
        if legacy_vla and d['type'] != 'step':
            continue  # 옛 어댑터는 window_open 을 파일에만 썼다 (bag 에는 step 만)
        if mismatch_vla and d.get('seq') == 1:
            d = dict(d, verdict='accept', sent=True, sent_target=[0.07, -1.0, 0.7, 0.3, None])
        out.append((120.1 + 0.01 * d.get('seq', 0), '/vla/decision', String(data=json.dumps(d, ensure_ascii=False))))
    out.sort(key=lambda e: e[0])
    for t, topic, msg in out:
        w.write(topic, serialize_message(msg), int(t * 1e9))
    del w  # 닫기 (메타데이터 기록)


def make(out, storage='mcap', mismatch=False, mismatch_hold=False, mismatch_vla=False, urdf=None,
         legacy_vla=False, folder_vla=True):
    """<out>/runs (회차 폴더), <out>/bag 을 새로 만든다. 돌려줌: (bag 경로, 회차 뿌리).
    urdf: bag /robot_description 에 넣을 파일 (기본: 저장소 URDF 가 있으면 그것).
    legacy_vla: joint_state 없는 옛 어댑터 기록. folder_vla=False: 회차 폴더에 vla.jsonl 을 두지 않음 (bag 만으로)."""
    if urdf is None and os.path.isfile(DEFAULT_URDF):
        urdf = DEFAULT_URDF
    lines, events = scenario()
    runs, bag = os.path.join(out, 'runs'), os.path.join(out, 'bag')
    for p in (runs, bag):
        if os.path.exists(p):
            shutil.rmtree(p)
    write_runs(runs, lines)
    if folder_vla:
        with open(os.path.join(runs, 'A', 'vla.jsonl'), 'w', encoding='utf-8') as f:
            f.writelines(json.dumps(d, ensure_ascii=False) + '\n' for d in vla_records(legacy_vla))
    write_bag(bag, events, storage, mismatch, mismatch_hold, mismatch_vla, urdf, legacy_vla)
    return bag, runs


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('out')
    ap.add_argument('--storage', default='mcap', choices=['mcap', 'sqlite3'])
    ap.add_argument('--mismatch', action='store_true')
    ap.add_argument('--mismatch-hold', action='store_true')
    ap.add_argument('--mismatch-vla', action='store_true')
    ap.add_argument('--legacy-vla', action='store_true')
    ap.add_argument('--urdf', default=DEFAULT_URDF, help='bag 의 /robot_description 에 넣을 URDF')
    a = ap.parse_args()
    bag, runs = make(a.out, a.storage, a.mismatch, a.mismatch_hold, a.mismatch_vla, a.urdf, a.legacy_vla)
    print(f'bag: {bag}\n회차 폴더: {runs}')


if __name__ == '__main__':
    main()
