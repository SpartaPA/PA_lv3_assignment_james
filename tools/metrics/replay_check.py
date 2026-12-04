#!/usr/bin/env python3
"""bag 과 회차 폴더로 판정을 다시 계산·대조 (project3overview ⑪, docs/test_plan_v1.md 3절).

  # 컨테이너 안 (rosbag2_py 필요). recycle_interfaces 가 든 워크스페이스도 source 해야 MissionStatus 를 읽는다
  source /opt/ros/lyrical/setup.bash && source ~/lv3_ws/install/setup.bash
  python3 tools/metrics/replay_check.py ~/recycle_bags/recycle_<…> ~/lv3_runs --by <재현자 이름> [--out replay.md]

행마다 "방식" 을 적는다 (test_plan 3절 재현 결과표):
  재계산    저장된 원출력·원 토픽을 판정 코드에 다시 넣어 판정을 새로 만든 것
            - VLA 후보 판정: vla.jsonl / bag /vla/decision 의 원출력 → 어댑터와 같은 decide() (ros2 run recycle_vla
              vla_recompute) → 기록된 verdict·check·성분·sent·전송값과 대조. 실행 파일이 없으면 건너뜀
            - VLM 선택·보류: run_log vlm_select 의 원출력 → vlm_core.parse_select + mission 과 같은 판단 함수
              (ros2 run recycle_mission vlm_recompute, tools/metrics/recompute_vlm.py) → 기록된 vlm_verdict·final_action·
              hold_reason·dropped 와 대조. 실행 파일이 없으면 건너뜀
            - 보류 뒤 후속 동작 차단: 보류(hold) 회차가 끝난 뒤 after_s 초 안의 원 토픽 /cmd_vel (0 아닌 명령),
              /navigate_to_pose·/arm_task 액션 상태·피드백 (수락된 목표), /arm_controller·/gripper_controller 명령,
              /joint_states 의 관절 움직임 (> metrics.yaml hold_check 값)
  무결성    같은 판정 결과가 두 곳에 똑같이 남았는지 (재계산이 아님): /mission/run_log ↔ mission.jsonl,
            /mission/status ↔ mission.jsonl, /safety/events (Gate 판단, 보조)
  단순 재생  (이 도구는 쓰지 않음 — ros2 bag play 로 본 것은 재현 결과표에 따로 적는다)

rosbag2_py 가 없으면 (노트북) 건너뛴다고 알리고 종료 코드 2.
종료 코드: 0 = 불일치 없음, 1 = 불일치 있음, 2 = bag 을 읽을 수 없음.
"""
import argparse
import collections
import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile
import warnings as _warnings

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import recompute_vlm  # noqa: E402
import runrec  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULT_URDF = os.path.join(REPO, 'models', 'robot', 'recycle_bot.urdf')

TOPICS = (
    '/mission/run_log', '/mission/status', '/safety/events',
    # 보류 차단 재계산용 원 토픽 (record.launch.py 와 같게)
    '/cmd_vel', '/joint_states', '/arm_controller/joint_trajectory', '/gripper_controller/joint_trajectory',
    '/navigate_to_pose/_action/status', '/navigate_to_pose/_action/feedback',
    '/arm_task/_action/status', '/arm_task/_action/feedback',
    # VLA 재계산용
    '/vla/decision', '/robot_description',
)
# 보조: 보류 회차에 있으면 안 되는 Gate 수락 (이동·팔 명령 미전송, 명세 7절 2번·9절)
MOTION_CHANNELS = ('arm', 'gripper', 'base')
INTEGRITY, RECOMPUTE, PARTIAL = '무결성', '재계산', '부분 재계산'
# action_msgs/GoalStatus: 1 ACCEPTED 2 EXECUTING 3 CANCELING 4 SUCCEEDED 5 CANCELED 6 ABORTED → 목표가 수락된 적 있음
ACCEPTED_STATUS = (1, 2, 3, 4, 5, 6)


def stamp_s(msg):
    """메시지 dict 의 header.stamp → 초. 없으면 None."""
    st = ((msg or {}).get('header') or {}).get('stamp') or {}
    if 'sec' not in st:
        return None
    return float(st.get('sec', 0)) + float(st.get('nanosec', 0)) * 1e-9


def _t(st):
    return float(st.get('sec', 0)) + float(st.get('nanosec', 0)) * 1e-9 if isinstance(st, dict) and 'sec' in st else None


def msg_time(m):
    """header.stamp, 없거나 0 이면 bag 에 기록된 받은 시각 (_bag_t).
    팔 궤적 명령은 header.stamp 를 0 으로 두는 경우가 많다 (0 = '바로 실행') → 회차 창에서 빠지지 않게."""
    t = stamp_s(m)
    return t if t else m.get('_bag_t')


# ---------------- 무결성 (같은 결과가 두 곳에 같게 남았나) ----------------

def runs_from_run_log(msgs, warnings):
    """/mission/run_log 메시지들 ({'data': JSON 문자열}) → 회차 목록 (기록 파일과 같은 집계 코드)."""
    recs = []
    for m in msgs:
        try:
            d = json.loads(m.get('data', ''))
        except ValueError:
            warnings.append('run_log: JSON 아님 — 건너뜀')
            continue
        if isinstance(d, dict):
            recs.append(d)
    return runrec.build_runs(recs, warnings)


def runs_from_status(msgs):
    """/mission/status 메시지들 (시간순) → {run_id: {start, end, outcome, interventions, states}}.
    status 는 상태가 바뀔 때 나오므로 시각은 근사값 (발행 시각).
    states: 미션 3계층 RUN 중이면 Task 이름 (Search, PlanPath, ...), 그 밖은 상위 상태 (COMPLETE 등).
    task 필드가 없는 옛 기록은 state 그대로."""
    out = collections.OrderedDict()
    for m in msgs:
        rid = m.get('run_id') or ''
        if not rid:
            continue
        t = stamp_s(m)
        r = out.setdefault(rid, {'start': None, 'end': None, 'outcome': '', 'interventions': 0, 'states': []})
        if m.get('run_active'):
            if r['start'] is None:
                r['start'] = t
        elif r['end'] is None and (m.get('run_outcome') or r['start'] is not None):
            r['end'] = t
            r['outcome'] = m.get('run_outcome', '')
        r['interventions'] = max(r['interventions'], int(m.get('interventions') or 0))
        st = m.get('task') or m.get('state', '')
        if st and (not r['states'] or r['states'][-1] != st):
            r['states'].append(st)
    return out


def safety_in_window(events, start, end):
    """회차 시간 [start, end] 안의 /safety/events → Counter('channel:verdict')."""
    c = collections.Counter()
    if start is None:
        return c
    for e in events:
        t = stamp_s(e)
        if t is None or t < start or (end is not None and t > end):
            continue
        c[f"{e.get('channel', '?')}:{e.get('verdict', '?')}"] += 1
    return c


def _close(a, b, tol):
    return a is not None and b is not None and abs(a - b) <= tol


def _row(rid, item, f, b, src, method, match, note=''):
    return {'run_id': rid, 'item': item, 'folder': f, 'bag': b, 'source': src, 'method': method, 'match': match,
            'note': note}


def hold_window(run, all_runs, after_s):
    """보류 뒤 확인 창: [보류 시각 = run_end.end, min(다음 회차 시작, 보류 + after_s)].
    보류 회차는 보류 판정에서 끝나므로 그 전의 동작(관측 자세 이동 등)은 정상이다. None = 보류 시각 모름."""
    end = run.get('end')
    if end is None or run.get('missing_end'):
        return None
    nxt = [r['start'] for r in all_runs if r.get('start') is not None and r['start'] > end]
    return end, min([end + float(after_s)] + nxt)


def compare(folder_runs, bag_runs, status_runs, safety_events, tol=1.0, after_s=5.0):
    """무결성 확인: 회차 폴더 ↔ bag 의 run_log·status·safety_events. 재계산이 아니다 (같은 결과의 두 사본 대조).

    match: True 일치 / False 불일치 / None 비교 불가 (한쪽 없음 등, 불일치로 세지 않음)."""
    rows = []
    fby = {r['run_id']: r for r in folder_runs}
    bby = {r['run_id']: r for r in bag_runs}

    def add(*a, **k):
        rows.append(_row(*a, **k))

    for rid in dict.fromkeys(list(fby) + list(bby) + list(status_runs)):  # 순서 유지, 중복 제거
        f, b, s = fby.get(rid), bby.get(rid), status_runs.get(rid)
        if f is None:
            add(rid, '회차 존재', '없음', '있음', 'run_log' if b else 'status', INTEGRITY, False,
                'bag 에만 있음 — 회차 폴더 누락 (같은 묶음으로 받았는지 확인)')
        if b is None and s is None:
            add(rid, '회차 존재', '있음', '없음', '-', INTEGRITY, None, 'bag 기록 범위 밖이거나 다른 bag')
            continue
        if b is not None and f is not None:
            add(rid, '결과', f['outcome'], b['outcome'], 'run_log', INTEGRITY, f['outcome'] == b['outcome'])
            add(rid, '자율 성공', f['autonomous_success'], b['autonomous_success'], 'run_log', INTEGRITY,
                f['autonomous_success'] == b['autonomous_success'])
            add(rid, '개입 수', len(f['interventions']), len(b['interventions']), 'run_log', INTEGRITY,
                len(f['interventions']) == len(b['interventions']))
            fc, bc = f['cycle_time_s'], b['cycle_time_s']
            add(rid, '사이클 타임 [s]', fc, bc, 'run_log', INTEGRITY,
                (fc is None and bc is None) or _close(fc, bc, 0.01),
                '한쪽이 하한 추정' if f['cycle_time_estimated'] != b['cycle_time_estimated'] else '')
            add(rid, '사이클 수', len(f['cycles']), len(b['cycles']), 'run_log', INTEGRITY,
                len(f['cycles']) == len(b['cycles']))
        ref = f or b
        if s is not None and ref is not None:
            so = s['outcome'] or ('(진행 중으로 끝남)' if s['end'] is None else '')
            add(rid, '결과', ref['outcome'], so, 'status', INTEGRITY,
                None if (s['end'] is None and ref['missing_end']) else ref['outcome'] == s['outcome'],
                'status 에 끝 없음' if s['end'] is None else '독립 출처 (상태 메시지)')
            dur_ref = (ref['end'] - ref['start']) if ref['end'] is not None and ref['start'] is not None else None
            dur_st = (s['end'] - s['start']) if s['end'] is not None and s['start'] is not None else None
            add(rid, '회차 시간 [s] (start→end)', dur_ref, dur_st, 'status', INTEGRITY,
                None if dur_ref is None or dur_st is None else _close(dur_ref, dur_st, tol),
                f'허용 차 {tol} s (status 는 상태 바뀔 때만 발행)')
            add(rid, '개입 수', len(ref['interventions']), s['interventions'], 'status', INTEGRITY,
                len(ref['interventions']) == s['interventions'])
        start, end = ((s or {}).get('start'), (s or {}).get('end'))
        if ref is not None and ref.get('start') is not None:
            start, end = ref['start'], ref['end']
        sc = safety_in_window(safety_events, start, end)
        if ref is not None:
            if ref['outcome'] == 'hold':
                hw = hold_window(ref, list(fby.values()) + list(bby.values()), after_s)
                if hw is None:
                    add(rid, '보류 뒤 Gate 수락 (보조)', 'hold', '보류 시각 모름', 'safety_events', INTEGRITY, None)
                else:
                    after = safety_in_window(safety_events, *hw)
                    moved = sum(v for k, v in after.items()
                                if k.split(':')[0] in MOTION_CHANNELS and k.endswith(':accept'))
                    add(rid, '보류 뒤 Gate 수락 (보조)', 'hold', f'Gate accept {moved}', 'safety_events', INTEGRITY,
                        moved == 0, ('보류 뒤 Gate 가 이동·팔 명령을 수락함 ' if moved else '') +
                        f'창 {hw[0]:.2f}~{hw[1]:.2f} s (보류 전 수락은 정상)')
            add(rid, 'Gate 판단 (회차 중)', '-', ', '.join(f'{k} {v}' for k, v in sorted(sc.items())) or '없음',
                'safety_events', INTEGRITY, None, '참고 (회차 폴더에는 없음)')
    return rows


# ---------------- 재계산: 보류 뒤 후속 동작 차단 (원 토픽) ----------------

def _in(t, w0, w1):
    return t is not None and w0 <= t <= w1


def hold_block_rows(run, topics, cfg, present, all_runs=()):
    """보류 회차 하나: 보류 판정(run_end.end) 뒤 after_s 초 안에 원 토픽에 후속 동작이 있었나.

    topics: {토픽: [메시지 dict]}, present: bag 에 있던 토픽 집합 (없는 토픽은 '확인 불가')."""
    rid = run['run_id']
    hw = hold_window(run, all_runs, cfg.get('after_s', 5.0))
    if hw is None:
        return [_row(rid, '보류 뒤 동작 차단', 'hold', '보류 시각 모름 (run_end 없음)', '-', RECOMPUTE, None)]
    w0, w1 = hw
    win = f'보류 뒤 창 {w0:.2f}~{w1:.2f} s (다음 회차 시작 또는 +{cfg.get("after_s", 5.0)} s 중 이른 쪽)'
    rows = []

    def add(item, src, found, detail):
        if src not in present:
            rows.append(_row(rid, item, '0 (보류)', 'bag 에 토픽 없음', src, RECOMPUTE, None, '확인 불가'))
        else:
            rows.append(_row(rid, item, '0 (보류)', detail, src, RECOMPUTE, found == 0, win))

    eps = float(cfg.get('cmd_vel_eps', 0.001))
    nz = 0
    for m in topics.get('/cmd_vel', []):
        if not _in(msg_time(m), w0, w1):
            continue
        tw = m.get('twist', m)  # TwistStamped 또는 Twist
        vals = [abs(float((tw.get(k) or {}).get(a, 0.0))) for k in ('linear', 'angular') for a in ('x', 'y', 'z')]
        nz += max(vals) > eps
    add('0 아닌 /cmd_vel', '/cmd_vel', nz, f'{nz} 건 (|v|·|w| > {eps})')

    for action in ('navigate_to_pose', 'arm_task'):
        st_topic, fb_topic = f'/{action}/_action/status', f'/{action}/_action/feedback'
        goals = set()
        for m in topics.get(st_topic, []):
            for g in m.get('status_list') or []:
                gi = g.get('goal_info') or {}
                if g.get('status') in ACCEPTED_STATUS and _in(_t(gi.get('stamp')), w0, w1):
                    goals.add(str((gi.get('goal_id') or {}).get('uuid')))
        fb = sum(1 for m in topics.get(fb_topic, []) if _in(msg_time(m), w0, w1))
        src = st_topic if st_topic in present else fb_topic
        add(f'{action} 목표 수락', src, len(goals) + fb, f'수락 목표 {len(goals)} · 피드백 {fb} 건')

    for topic in ('/arm_controller/joint_trajectory', '/gripper_controller/joint_trajectory'):
        n = sum(1 for m in topics.get(topic, []) if _in(msg_time(m), w0, w1))
        add(f'{topic.split("/")[1]} 명령', topic, n, f'{n} 건')

    lo, hi = {}, {}
    for m in topics.get('/joint_states', []):
        if not _in(msg_time(m), w0, w1):
            continue
        for name, pos in zip(m.get('name') or [], m.get('position') or []):
            lo[name] = min(lo.get(name, pos), pos)
            hi[name] = max(hi.get(name, pos), pos)
    moved = []
    for names, thr in ((cfg.get('arm_joints') or [], float(cfg.get('joint_motion_rad', 0.02))),
                       (cfg.get('gripper_joints') or [], float(cfg.get('gripper_motion_m', 0.002)))):
        for j in names:
            if j in lo and hi[j] - lo[j] > thr:
                moved.append(f'{j} {hi[j] - lo[j]:.3f}')
    add('관절 움직임', '/joint_states', len(moved),
        ', '.join(moved) or f'없음 (팔 > {cfg.get("joint_motion_rad")} rad, 그리퍼 > {cfg.get("gripper_motion_m")} m)')
    return rows


# ---------------- 재계산: VLA 후보 판정 (같은 decide()) ----------------

def find_vla_recompute(explicit=None):
    """vla_recompute 실행 파일: --vla-recompute, $VLA_RECOMPUTE, PATH, $AMENT_PREFIX_PATH/lib/recycle_vla/."""
    for c in (explicit, os.environ.get('VLA_RECOMPUTE'), shutil.which('vla_recompute')):
        if c and os.path.isfile(c) and os.access(c, os.X_OK):
            return c
    for prefix in (os.environ.get('AMENT_PREFIX_PATH') or '').split(os.pathsep):
        c = os.path.join(prefix, 'lib', 'recycle_vla', 'vla_recompute')
        if prefix and os.path.isfile(c) and os.access(c, os.X_OK):
            return c
    return None


def bag_vla_lines(bag_decisions):
    """bag /vla/decision → (회차별 window_open, step 줄 목록). 회차 = window_open 의 mission_run_id (없으면 no_run)."""
    windows, steps = collections.defaultdict(list), []
    for m in bag_decisions:
        try:
            d = json.loads(m.get('data', ''))
        except ValueError:
            continue
        if d.get('type') == 'window_open':
            windows[d.get('mission_run_id') or 'no_run'].append(d)
        elif d.get('type') == 'step':
            steps.append(d)
    return dict(windows), steps


def vla_inputs(run_dir, bag_decisions, rid=None):
    """재계산에 넣을 줄 (회차 하나): window_open (역할·관절·pre-grasp·검사값) + 그 창들의 step 줄.
    bag /vla/decision 에 있으면 bag 것을 쓰고, 없으면 회차 폴더 vla.jsonl 것. 돌려줌: (줄 목록, 출처, 경고)."""
    rid = rid or os.path.basename(run_dir)
    recs = runrec.read_jsonl(os.path.join(run_dir, 'vla.jsonl')) if run_dir else []
    f_windows = [r for r in recs if r.get('type') == 'window_open']
    b_windows_all, b_steps = bag_vla_lines(bag_decisions)
    b_windows = b_windows_all.get(rid, [])
    warns = []
    if b_windows and f_windows:
        fb, ff = {w.get('run_id') for w in b_windows}, {w.get('run_id') for w in f_windows}
        if fb != ff:
            warns.append(f'창 목록이 bag {sorted(fb)} 와 회차 폴더 {sorted(ff)} 에서 다름 → bag 기준')
    windows = b_windows or f_windows
    if not windows:
        return [], '', warns
    ids = {w.get('run_id') for w in windows}
    from_bag = [d for d in b_steps if d.get('run_id') in ids]
    w_src = 'bag window_open' if b_windows else '폴더 window_open'
    if from_bag:
        return windows + from_bag, f'bag /vla/decision ({w_src})', warns
    return windows + [r for r in recs if r.get('type') == 'step' and r.get('run_id') in ids], \
        f'폴더 vla.jsonl ({w_src})', warns


def run_vla_recompute(exe, lines, urdf):
    """vla_recompute --json 실행 → (결과 dict, 오류 문자열)."""
    with tempfile.NamedTemporaryFile('w', suffix='.jsonl', delete=False, encoding='utf-8') as f:
        f.writelines(json.dumps(x, ensure_ascii=False) + '\n' for x in lines)
        path = f.name
    try:
        p = subprocess.run([exe, path, '--urdf', urdf, '--json'], capture_output=True, text=True, timeout=300)
        if p.returncode not in (0, 1):
            return None, (p.stderr or p.stdout).strip()[:300]
        return json.loads(p.stdout), ''
    except (OSError, subprocess.SubprocessError, ValueError) as e:
        return None, str(e)
    finally:
        os.unlink(path)


def vla_rows(rid, result, source):
    """vla_recompute 결과 → 행 (회차 하나)."""
    c = result.get('counts') or {}
    n_match, n_bad, n_part, n_skip = (c.get(k, 0) for k in ('match', 'mismatch', 'partial', 'skipped'))
    compared = n_match + n_bad + n_part
    method = PARTIAL if n_part else RECOMPUTE
    note = f'출처 {source}'
    if n_part:
        note += f' · partial {n_part}: joint_state 가 기록에 없어 형식 검사까지만'
    if n_skip:
        note += f' · 건너뜀 {n_skip} (busy·창 정보 없음)'
    rows = [_row(rid, 'VLA 후보 판정 (verdict·check·성분·sent·전송값)', f'기록 {compared} 건',
                 f'일치 {n_match} · 불일치 {n_bad} · 부분 {n_part}', 'vla_recompute', method,
                 (n_bad == 0) if compared else None, note)]
    for st in result.get('steps') or []:
        if st.get('status') == 'mismatch':
            rows.append(_row(rid, f"VLA seq {st.get('seq')} ({st.get('run_id')})", st.get('logged_verdict'),
                             st.get('recomputed_verdict'), 'vla_recompute', RECOMPUTE, False,
                             '; '.join(st.get('diffs') or [])))
    return rows


# ---------------- 출력 ----------------

def summarize_rows(rows):
    return {'compared': sum(1 for r in rows if r['match'] is not None),
            'mismatch': sum(1 for r in rows if r['match'] is False),
            'runs': len({r['run_id'] for r in rows}),
            'by_method': dict(collections.Counter(r['method'] for r in rows if r['match'] is not None))}


def render_md(rows, bag_dir, run_root, info, warnings, by=''):
    s = summarize_rows(rows)
    L = [f'# bag 재현 대조 — {bag_dir}', '', f'- 회차 폴더: {run_root}', f"- 재현자: {by or '(--by 로 적을 것)'}",
         f"- bag: {info.get('storage', '?')} · 메시지 {info.get('count', '?')} · 토픽별 {info.get('topics', {})}",
         f"- 회차 {s['runs']} · 비교 {s['compared']} 항목 (방식별 {s['by_method']}) · **불일치 {s['mismatch']}**",
         f'- **{RECOMPUTE}**: 저장된 원출력·원 토픽을 판정 코드에 다시 넣어 새로 판정 (VLA 후보 판정, 보류 뒤 동작 차단).',
         f'- **{INTEGRITY}**: 같은 판정 결과가 bag 과 회차 폴더에 똑같이 남았는지 확인 (재계산 아님 — 회차 결과·사이클 타임).',
         '- VLM 선택·보류 재계산: run_log vlm_select 원출력 → parse_select·같은 판단 함수 (vlm_recompute). '
         '모델 재추론은 하지 않는다.', '',
         '| 회차 | 항목 | 회차 폴더 | bag 재계산·대조 | 출처 | 방식 | 일치 | 재현자 | 비고 |',
         '|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        m = {True: '✓', False: '**✗**', None: '—'}[r['match']]
        fv = f"{r['folder']:.3f}" if isinstance(r['folder'], float) else r['folder']
        bv = f"{r['bag']:.3f}" if isinstance(r['bag'], float) else r['bag']
        L.append(f"| {r['run_id']} | {r['item']} | {fv} | {bv} | {r['source']} | {r['method']} | {m} | {by} | "
                 f"{r['note']} |")
    if warnings:
        L += ['', '## 경고', ''] + [f'- {w}' for w in warnings]
    return '\n'.join(L)


# ---------------- bag 읽기 (rosbag2_py) ----------------

def read_bag(bag_dir, topics=TOPICS):
    """bag → ({토픽: [메시지 dict (시간순)]}, info). rosbag2_py 가 없으면 ImportError.
    타입을 불러올 수 없는 토픽 (nav2_msgs 미설치 등) 은 건너뛰고 info['skipped_topics'] 에 남긴다."""
    import rosbag2_py  # noqa: F401  (없으면 여기서 ImportError)
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py import message_to_ordereddict
    from rosidl_runtime_py.utilities import get_message

    info = rosbag2_py.Info().read_metadata(bag_dir, '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes, skipped = {}, {}
    for t in topics:
        if t in types:
            try:
                classes[t] = get_message(types[t])
            except (AttributeError, ModuleNotFoundError, ValueError) as e:
                skipped[t] = f'{types[t]}: {e}'
    if classes:
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(classes)))
    out = {t: [] for t in topics}
    counts = collections.Counter()
    while classes and reader.has_next():
        with _warnings.catch_warnings():  # Lyrical: read_next 는 받은 시각만 준다는 DeprecationWarning (받은 시각만 씀)
            _warnings.simplefilter('ignore', DeprecationWarning)
            topic, data, t_ns = reader.read_next()
        d = json.loads(json.dumps(message_to_ordereddict(deserialize_message(data, classes[topic])), default=str))
        d['_bag_t'] = t_ns * 1e-9
        out[topic].append(d)
        counts[topic] += 1
    return out, {'storage': info.storage_identifier, 'count': info.message_count, 'topics': dict(counts),
                 'present': sorted(classes), 'missing_topics': [t for t in topics if t not in types],
                 'skipped_topics': skipped}


def vlm_rows(results, source):
    """recompute_vlm 결과 → 행 (vlm_select 기록 하나에 한 행)."""
    rows = []
    for r in results:
        lg, rc = r['logged'], r['recomputed']
        f = f"{lg.get('vlm_verdict')} → {lg.get('final_action')} / {lg.get('hold_reason') or '-'}"
        b = f"{rc.get('vlm_verdict')} → {rc.get('final_action')} / {rc.get('hold_reason') or '-'}" if rc else '-'
        t = r.get('t')
        item = 'VLM 선택·보류' + (f' (t={t:.3f})' if isinstance(t, (int, float)) else '')
        match = {'match': True, 'mismatch': False}.get(r['status'])
        rows.append(_row(r['run_id'], item, f, b, 'vlm_recompute', r['method'], match,
                         '; '.join([f'출처 {source}'] + r['diffs'] + r['notes'])))
    return rows


def check(msgs, info, run_root, cfg, tol=1.0, exe=None, urdf=None, vlm_exe=None):
    """bag 메시지 + 회차 폴더 → (행, 경고). main 과 시험이 같이 쓴다."""
    warnings = [f'bag 에 토픽 없음: {t}' for t in info.get('missing_topics', [])]
    warnings += [f'토픽 타입을 불러오지 못해 건너뜀: {t} ({why})' for t, why in info.get('skipped_topics', {}).items()]
    folder = runrec.build_runs(runrec.load_records(run_root, warnings), warnings)
    bag_runs = runrec.build_runs([], warnings) if not msgs.get('/mission/run_log') else \
        runs_from_run_log(msgs['/mission/run_log'], warnings)
    rows = compare(folder, bag_runs, runs_from_status(msgs.get('/mission/status', [])),
                   msgs.get('/safety/events', []), tol, cfg['hold_check'].get('after_s', 5.0))
    present = set(info.get('present', []))
    for r in folder:
        if r['outcome'] == 'hold':
            rows += hold_block_rows(r, msgs, cfg['hold_check'], present, folder + bag_runs)
    # VLA: 회차 폴더마다 vla.jsonl 이 있으면
    exe = exe if exe is not None else find_vla_recompute()
    vla_dirs = {os.path.basename(os.path.dirname(p)): os.path.dirname(p)
                for p in glob.glob(os.path.join(run_root, '*', 'vla.jsonl'))}
    for k in bag_vla_lines(msgs.get('/vla/decision', []))[0]:
        vla_dirs.setdefault(k, None)  # bag 에만 창이 있는 회차 (회차 폴더 기록 없음)
    if vla_dirs and not exe:
        warnings.append('vla_recompute 실행 파일 없음 → VLA 재계산 건너뜀 (recycle_vla 빌드·source 후 다시)')
    tmp_urdf = None
    if vla_dirs and exe:
        if not urdf:
            desc = msgs.get('/robot_description') or []
            if desc and desc[0].get('data'):
                with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False, encoding='utf-8') as f:
                    f.write(desc[0]['data'])
                    urdf = tmp_urdf = f.name
            else:
                urdf = DEFAULT_URDF
                warnings.append(f'bag 에 /robot_description 없음 → 저장소 URDF 로 재계산 ({urdf}) — 실행 당시와 같은지 확인')
        for rid, d in sorted(vla_dirs.items()):
            lines, source, vw = vla_inputs(d, msgs.get('/vla/decision', []), rid)
            warnings += [f'{rid} VLA: {w}' for w in vw]
            if not lines:
                continue
            res, err = run_vla_recompute(exe, lines, urdf)
            if res is None:
                rows.append(_row(rid, 'VLA 후보 판정', '-', f'재계산 실패: {err}', 'vla_recompute', RECOMPUTE, None))
                continue
            warnings += [f'{rid} VLA: {w}' for w in res.get('warnings') or []]
            rows += vla_rows(rid, res, source)
        if tmp_urdf:
            os.unlink(tmp_urdf)
    # VLM 선택·보류: bag /mission/run_log 의 vlm_select (없으면 회차 폴더 mission.jsonl)
    vlm_recs, vlm_src = [], ''
    if msgs.get('/mission/run_log'):
        bag_recs = []
        for m in msgs['/mission/run_log']:
            try:
                bag_recs.append(json.loads(m.get('data', '')))
            except ValueError:
                continue  # 깨진 줄은 무결성 대조에서 이미 경고
        vlm_recs, vlm_src = recompute_vlm.select_records(bag_recs), 'bag /mission/run_log'
    if not vlm_recs:
        vlm_recs, vlm_src = recompute_vlm.select_records(runrec.load_records(run_root)), '폴더 mission.jsonl'
    vlm_exe = vlm_exe if vlm_exe is not None else recompute_vlm.find_vlm_recompute()
    if vlm_recs and not vlm_exe:
        warnings.append('vlm_recompute 실행 파일 없음 → VLM 선택 재계산 건너뜀 (recycle_mission 빌드·source 후 다시)')
    elif vlm_recs:
        res, vw = recompute_vlm.recompute(vlm_recs, vlm_exe)
        warnings += [f'VLM: {w}' for w in vw]
        rows += vlm_rows(res, vlm_src)
    return rows, warnings


def main(argv=None):
    ap = argparse.ArgumentParser(description='bag·회차 폴더로 판정 재계산·무결성 대조')
    ap.add_argument('bag_dir')
    ap.add_argument('run_root', help='회차 기록 뿌리 폴더 (~/lv3_runs)')
    ap.add_argument('--by', default='', help='재현자 이름 (시험한 사람과 다른 팀원)')
    ap.add_argument('--tol', type=float, default=1.0, help='status 로 잰 회차 시간 허용 차 [s] (기본 1.0)')
    ap.add_argument('--config', help='판정 값 yaml (기본 tools/metrics/metrics.yaml)')
    ap.add_argument('--urdf', help='VLA 재계산 URDF (기본: bag 의 /robot_description)')
    ap.add_argument('--vla-recompute', help='vla_recompute 실행 파일 경로 (기본: 설치된 recycle_vla)')
    ap.add_argument('--vlm-recompute', help='vlm_recompute 실행 파일 경로 (기본: 설치된 recycle_mission)')
    ap.add_argument('--out', help='결과 파일 (.json 이면 JSON, 그 밖은 Markdown)')
    a = ap.parse_args(argv)
    try:
        msgs, info = read_bag(os.path.expanduser(a.bag_dir))
    except ImportError as e:
        print(f'rosbag2_py 를 쓸 수 없어 건너뜀 ({e}). 컨테이너 안에서 '
              f'`source /opt/ros/lyrical/setup.bash && source ~/lv3_ws/install/setup.bash` 후 다시 실행하세요.\n'
              f'회차 폴더 지표만 필요하면: python3 tools/metrics/metrics.py {a.run_root}', file=sys.stderr)
        return 2
    except Exception as e:  # noqa: BLE001  (메타데이터 없음·타입 못 찾음 등)
        print(f'bag 을 읽지 못함: {e}', file=sys.stderr)
        return 2
    cfg = runrec.load_config(a.config)
    rows, warnings = check(msgs, info, os.path.expanduser(a.run_root), cfg, a.tol,
                           find_vla_recompute(a.vla_recompute), a.urdf,
                           recompute_vlm.find_vlm_recompute(a.vlm_recompute))
    md = render_md(rows, a.bag_dir, a.run_root, info, warnings, a.by)
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            if a.out.endswith('.json'):
                json.dump({'info': info, 'by': a.by, 'summary': summarize_rows(rows), 'rows': rows,
                           'warnings': warnings}, f, ensure_ascii=False, indent=2, default=str)
            else:
                f.write(md + '\n')
    print(md)
    return 1 if summarize_rows(rows)['mismatch'] else 0


if __name__ == '__main__':
    sys.exit(main())
