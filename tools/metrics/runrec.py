"""회차 기록 읽기 (ROS 없이). metrics.py · replay_check.py 가 같이 쓴다.

기록 형식 (ros2/common/recycle_mission_core/src/record/run_record.cpp, docs/architecture.md "회차 (run)"):
  <뿌리>/<run_id>/mission.jsonl   run_start · cycle · intervention · mission_end · run_end 줄
  <뿌리>/<run_id>/vlm_log.jsonl   VLM 판단 기록 (vlm_verifier)
  <뿌리>/<run_id>/vla.jsonl       VLA 어댑터 창 기록 (window_open · step · gate · result ...)
  <뿌리>/no_run/                  회차 밖 기록 (interventions.jsonl 등)
  <뿌리>/relabel.jsonl            회차 종류 정정 (원본은 고치지 않음)

회차는 run_start 로 센다. run_end 가 없으면 (SIGKILL·전원 차단) aborted (사유 모름) 로 분모에 남긴다.
"""
import datetime as _dt
import glob
import json
import os

META_KEYS = ('run_kind', 'test_type', 'env', 'mission_version', 'input_source')
OUTCOMES = ('success', 'fail', 'unconfirmed', 'no_target', 'aborted', 'hold', 'cycle_limit')
# relabel 로 바꿀 수 있는 필드. outcome·interventions 같은 결과는 정정 대상이 아니다 (평가 후 유리하게 바꾸기 금지, 명세 14절)
RELABEL_FIELDS = ('run_kind', 'test_type', 'void')


def find_ros2_pkg(repo, pkg):
    """저장소 ros2/ 아래에서 패키지 폴더 (package.xml 이 있는 <pkg> 폴더) 를 재귀로 찾는다. 없으면 None.
    묶음 폴더 (ros2/<묶음>/<pkg>) 든 평평한 옛 배치 (ros2/<pkg>) 든 깊이와 무관하게 찾는다."""
    base = os.path.join(repo, 'ros2')
    for dirpath, dirnames, filenames in os.walk(base):
        if 'package.xml' in filenames:  # 패키지 안은 더 내려가지 않는다 (패키지는 겹치지 않음)
            if os.path.basename(dirpath) == pkg:
                return dirpath
            dirnames[:] = []
            continue
        dirnames[:] = sorted(d for d in dirnames if not d.startswith('.') and d not in ('build', 'install', 'log'))
    return None


def read_jsonl(path, warnings=None):
    """JSON 줄 목록. 깨진 줄은 건너뛰고 warnings 에 남긴다 (전원 차단으로 마지막 줄이 잘릴 수 있음)."""
    out = []
    try:
        with open(path, encoding='utf-8') as f:
            for n, line in enumerate(f, 1):
                line = line.strip()
                if not line:
                    continue
                try:
                    d = json.loads(line)
                except ValueError:
                    if warnings is not None:
                        warnings.append(f'{path}:{n} JSON 아님 — 건너뜀')
                    continue
                if isinstance(d, dict):
                    out.append(d)
    except OSError as e:
        if warnings is not None:
            warnings.append(f'{path}: 읽기 실패 ({e})')
    return out


def mission_files(root):
    """회차 기록 파일: <뿌리>/<run_id>/mission.jsonl (지금), <뿌리>/mission_*.jsonl (예전 형식)."""
    return sorted(glob.glob(os.path.join(root, '*', 'mission.jsonl'))) + \
        sorted(glob.glob(os.path.join(root, 'mission_*.jsonl')))


def load_records(root, warnings=None):
    """회차 기록 줄 전부. 같은 회차가 새 형식(<run_id>/mission.jsonl)과 예전 형식(mission_*.jsonl)에 둘 다 있으면
    새 형식만 쓴다 (cycle·intervention 줄이 두 번 세지지 않게)."""
    new_files = sorted(glob.glob(os.path.join(root, '*', 'mission.jsonl')))
    old_files = sorted(glob.glob(os.path.join(root, 'mission_*.jsonl')))
    records = []
    for f in new_files:
        records += read_jsonl(f, warnings)
    seen = {d.get('run_id') for d in records if d.get('run_id')}
    dup = set()
    for f in old_files:
        for d in read_jsonl(f, warnings):
            if d.get('run_id') in seen:
                dup.add(d['run_id'])
                continue
            records.append(d)
    if dup and warnings is not None:
        warnings.append(f'같은 회차가 새·예전 기록 형식에 둘 다 있음 → 새 형식(<run_id>/mission.jsonl)만 씀: '
                        f'{", ".join(sorted(dup))}')
    orphan = os.path.join(root, 'no_run', 'interventions.jsonl')
    if os.path.exists(orphan):
        records += read_jsonl(orphan, warnings)
    return records


def _num(v):
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def _iv_key(iv):
    return (round(_num(iv.get('t')) or 0.0, 3), iv.get('kind', ''), iv.get('reason', ''))


def build_runs(records, warnings=None, say_inputs=None):
    """JSON 줄들 → 회차 목록 (run_start 순서). 회차 dict 의 키:

    run_id, run_kind·test_type·env·mission_version·input_source, outcome, fail_stage, reason, missing_end,
    interventions (run_end 목록 ∪ intervention 줄, 중복 제거), autonomous_success, cycles (cycle 줄),
    start, end, t0 (사이클 타임 시작 = 지시 받은 시각, 없으면 회차 시작), t1, cycle_time_s, cycle_time_estimated,
    duration_s (run_end 값), wall_start, wall_end, instruction_text, params, start_record, end_record
    say_inputs: {run_id: 지시 입력 벽시계 epoch} (load_say_inputs) — 있으면 사이클 타임 t0 로 쓴다 (t0_source 에 표시)
    """
    starts, ends, cycles, ivs, last_t = [], {}, {}, {}, {}
    seen = set()
    for d in records:
        typ, rid = d.get('type'), d.get('run_id')
        for k in ('end', 't', 'start'):
            t = _num(d.get(k))
            if t is not None and rid:
                last_t[rid] = max(last_t.get(rid, t), t)
        if typ == 'run_start':
            if rid in seen:
                if warnings is not None:
                    warnings.append(f'run_start 중복: {rid} — 첫 줄만 씀')
                continue
            seen.add(rid)
            starts.append(d)
        elif typ == 'run_end':
            if rid in ends:
                if warnings is not None:
                    warnings.append(f'run_end 중복: {rid} — 첫 줄만 씀')
                continue
            ends[rid] = d
        elif typ == 'cycle':
            cycles.setdefault(rid, []).append(d)
        elif typ == 'intervention' and rid and rid != 'none':
            ivs.setdefault(rid, []).append(d)
    for rid in ends:
        if rid not in seen and warnings is not None:
            warnings.append(f'run_end 만 있고 run_start 없음: {rid} — 집계에 넣지 않음 (기록 파일 누락 확인)')

    runs = []
    for s in starts:
        rid = s.get('run_id')
        e = ends.get(rid)
        r = {'run_id': rid, 'start_record': s, 'end_record': e, 'missing_end': e is None}
        for k in META_KEYS:
            r[k] = s.get(k) if s.get(k) is not None else (e or {}).get(k)
        ins = s.get('instruction') or {}
        r['instruction_text'] = ins.get('text', '') or (e or {}).get('instruction_text', '')
        r['params'] = s.get('params') or {}
        r['wall_start'] = s.get('wall_start') or ins.get('wall_start', '')
        r['wall_end'] = (e or {}).get('wall_end', '')
        r['cycles'] = cycles.get(rid, [])
        # 개입: run_end 목록과 intervention 줄을 합친다 (run_end 가 없어도 개입 줄이 있으면 센다)
        merged = {}
        for iv in list((e or {}).get('interventions') or []) + ivs.get(rid, []):
            merged.setdefault(_iv_key(iv), {k: iv.get(k) for k in ('t', 'wall', 'kind', 'reason', 'state')})
        r['interventions'] = sorted(merged.values(), key=lambda iv: _num(iv.get('t')) or 0.0)
        if e is None:
            r.update(outcome='aborted', fail_stage='', reason='unknown (run_end 없음 — 노드가 강제 종료됨)')
        else:
            r.update(outcome=e.get('outcome', ''), fail_stage=e.get('fail_stage', ''), reason=e.get('reason', ''))
        r['autonomous_success'] = r['outcome'] == 'success' and not r['interventions']
        if e is not None and e.get('autonomous_success') is True and r['interventions']:
            if warnings is not None:
                warnings.append(f'{rid}: run_end 는 autonomous_success=true 인데 개입 줄이 있음 → 자율 성공 아님으로 셈')
        # 사이클 타임: 명세 7·11절 t0 = 최초 지시 입력, t1 = COMPLETE 또는 중단
        start = _num(s.get('start'))
        received = _num(ins.get('received'))
        r['start'] = start
        r['t0'] = received if received is not None and received > 0 else start
        r['t0_source'] = 'instruction.received' if r['t0'] is not None and r['t0'] == received else 'run_start.start'
        # 사람이 지시를 입력한 시각 (say.py say_log.jsonl 의 t_input, 벽시계) 이 있으면 그것을 t0 로:
        # t0 = start − (start 벽시계 − t_input). wall_start 가 초 단위라 최대 1 s 짧게 잴 수 있다
        say_t = (say_inputs or {}).get(rid)
        w0 = wall_epoch(r.get('wall_start') or s.get('wall_start'))
        if say_t is not None and w0 is not None and start is not None:
            lead_s = w0 - say_t
            if -1.0 <= lead_s <= 3600.0:
                r['t0'] = start - max(0.0, lead_s)
                r['t0_source'] = 'say_log.t_input'
            elif warnings is not None:
                warnings.append(f'{rid}: say_log t_input 이 회차 시작과 {lead_s:.1f} s 차이 → 쓰지 않음 (시계 확인)')
        r['duration_s'] = _num((e or {}).get('duration_s'))
        end = _num((e or {}).get('end'))
        r['cycle_time_estimated'] = False
        if end is None and e is None:
            # run_end 없음: 마지막으로 보인 시각까지 = 하한 추정 (실제는 더 길 수 있음)
            end = last_t.get(rid)
            r['cycle_time_estimated'] = True
        r['end'] = end
        r['t1'] = end
        ct = None
        if r['t0'] is not None and end is not None:
            ct = end - r['t0']
            if ct < 0:
                if warnings is not None:
                    warnings.append(f'{rid}: 사이클 타임 음수 ({ct:.3f} s, 시계 되감김?) → 측정 불가로 둠')
                ct = None
        r['cycle_time_s'] = ct
        runs.append(r)
    return runs


def load_relabels(root, warnings=None):
    """<뿌리>/relabel.jsonl (회차 폴더 옆) + <뿌리>/<run_id>/relabel.jsonl."""
    files = [os.path.join(root, 'relabel.jsonl')] + sorted(glob.glob(os.path.join(root, '*', 'relabel.jsonl')))
    out = []
    for f in files:
        if os.path.exists(f):
            for d in read_jsonl(f, warnings):
                d = dict(d)
                d['_file'] = f
                out.append(d)
    return out


def valid_test_type(v):
    """run_record.cpp check_run_meta 와 같은 규칙: full 또는 unit_<소문자·숫자·_>."""
    return isinstance(v, str) and (v == 'full' or (v.startswith('unit_') and len(v) > 5 and
                                                   all(c.islower() or c.isdigit() or c == '_' for c in v)
                                                   and v.isascii()))


def shrinks_denominator(before, after):
    """정정이 eval 전체 공정 분모에서 이 회차를 뺐나 (연습으로·무효·단위 시험으로)."""
    def counted(r):
        return r.get('run_kind') == 'eval' and r.get('test_type') == 'full' and not r.get('void')
    return counted(before) and not counted(after)


def apply_relabels(runs, relabels):
    """정정을 원본 위에 적용한 새 회차 목록과 (적용됨, 거부됨) 목록. 원본 dict·파일은 바꾸지 않는다.

    규칙 (docs/architecture.md "회차 종류를 나중에 바로잡기"):
      - 연습 → 평가 는 거부 (2-4: 끝난 뒤 평가용으로 바꾸지 않음)
      - from 이 원본 값과 다르면 거부
      - 사유(reason) 가 없으면 거부 (평가 회차를 분모에서 빼는 것이므로)
      - void=true 는 무효 처리 (집계에서 빼지만 보고서에 따로 남김)
      - outcome 등 결과 필드는 정정 대상이 아님
    """
    by_id = {r['run_id']: dict(r) for r in runs}
    applied, rejected = [], []
    for rl in relabels:
        rid, field = rl.get('run_id'), rl.get('field')
        why = ''
        if rid not in by_id:
            why = '해당 회차 없음'
        elif field not in RELABEL_FIELDS:
            why = f'정정할 수 없는 필드 ({field}) — 허용: {", ".join(RELABEL_FIELDS)}'
        elif not str(rl.get('reason', '')).strip():
            why = '사유(reason) 없음'
        else:
            cur = by_id[rid].get(field, False if field == 'void' else None)
            if field == 'void' and not isinstance(rl.get('to'), bool):
                why = f'void 는 JSON true/false 만 (문자열·숫자 아님): {rl.get("to")!r}'
            elif field == 'void' and 'from' in rl and not isinstance(rl.get('from'), bool):
                why = f'void from 은 JSON true/false 만: {rl.get("from")!r}'
            elif 'from' in rl and rl.get('from') != cur:
                why = f'from={rl.get("from")!r} 이 현재 값 {cur!r} 과 다름'
            elif field == 'run_kind' and cur == 'practice' and rl.get('to') == 'eval':
                why = '연습 → 평가 정정은 허용하지 않음 (새 회차로 다시 시험)'
            elif field == 'run_kind' and rl.get('to') not in ('practice', 'eval'):
                why = f'run_kind 값이 아님: {rl.get("to")!r}'
            elif field == 'test_type' and not valid_test_type(rl.get('to')):
                why = f'test_type 은 full 또는 unit_<기능> (소문자·숫자·_): {rl.get("to")!r}'
        if why:
            rejected.append(dict(rl, rejected_reason=why))
            continue
        r = by_id[rid]
        before = dict(r)
        r[field] = rl.get('to')
        r.setdefault('relabels', []).append(rl)
        rl = dict(rl)
        if shrinks_denominator(before, r):
            rl['shrinks_denominator'] = True
            rl['original_outcome'] = before.get('outcome')
            rl['was_autonomous_success'] = bool(before.get('autonomous_success'))
        applied.append(rl)
    return [by_id[r['run_id']] for r in runs], applied, rejected


def parse_when(text):
    """--since/--until: 'YYYY-MM-DD' 또는 'YYYY-MM-DDTHH:MM[:SS]' → 현지 시각 (naive)."""
    for fmt in ('%Y-%m-%dT%H:%M:%S', '%Y-%m-%dT%H:%M', '%Y-%m-%d %H:%M:%S', '%Y-%m-%d %H:%M', '%Y-%m-%d', '%Y%m%d'):
        try:
            return _dt.datetime.strptime(text, fmt)
        except ValueError:
            pass
    raise ValueError(f'날짜 형식이 아님: {text!r} (예: 2026-12-05 또는 2026-12-05T14:00)')


def run_wall_start(run):
    """회차 시작 현지 시각 (naive). wall_start ('%Y-%m-%dT%H:%M:%S%z', 기록한 PC 의 현지 시각) 의 앞 19자,
    없으면 run_id 앞부분 (<YYYYmmdd-HHMMSS>-...). 못 구하면 None."""
    w = run.get('wall_start') or ''
    try:
        return _dt.datetime.strptime(w[:19], '%Y-%m-%dT%H:%M:%S')
    except ValueError:
        pass
    try:
        return _dt.datetime.strptime((run.get('run_id') or '')[:15], '%Y%m%d-%H%M%S')
    except ValueError:
        return None


def run_files(root, run_id, name):
    """회차 폴더 안 파일 경로 (mission 의 run_dir_name 과 같은 규칙으로 폴더 이름을 만든다)."""
    ok = set('ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_.')  # ASCII 만 (C++ run_dir_name 과 같게)
    safe = ''.join(c if c in ok else '_' for c in (run_id or '')).lstrip('.') or 'no_run'
    return os.path.join(root, safe, name)


# ---------------- 설정 · 계획 회차 · 배치 실측 ----------------

DEFAULT_CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'metrics.yaml')


def load_config(path=None):
    """tools/metrics/metrics.yaml (placement_tolerance_mm, hold_check). yaml 이 없으면 기본값."""
    cfg = {'placement_tolerance_mm': None,
           'hold_check': {'after_s': 5.0, 'cmd_vel_eps': 0.001, 'joint_motion_rad': 0.02, 'gripper_motion_m': 0.002,
                          'arm_joints': ['joint1', 'joint2', 'joint3', 'joint4'],
                          'gripper_joints': ['gripper_left_joint']}}
    path = path or DEFAULT_CONFIG
    try:
        import yaml
        with open(path, encoding='utf-8') as f:
            got = yaml.safe_load(f) or {}
    except (OSError, ImportError):
        return cfg
    cfg['placement_tolerance_mm'] = got.get('placement_tolerance_mm', cfg['placement_tolerance_mm'])
    cfg['hold_check'].update(got.get('hold_check') or {})
    return cfg


def load_planned(path, warnings):
    """planned_runs.yaml: 평가 전에 정한 전체 공정 평가 회차 목록 (test_plan E1 의 N).

    planned:
      - {slot: FULL-01, run_id: "20261210-101500-eval-1", test_type: full, env: real}
      - {slot: FULL-02, run_id: ""}        # 시작했는데 기록이 없거나 아직 ID 를 못 적음
    회차 ID 는 mission_master 가 시작 때 만들므로 slot 을 먼저 적고 시작 뒤 run_id 를 채운다."""
    import yaml
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    out = []
    for i, p in enumerate(data.get('planned') or [], 1):
        if not isinstance(p, dict):
            warnings.append(f'{path}: {i}번째 항목이 맵이 아님 — 건너뜀')
            continue
        out.append({'slot': str(p.get('slot') or f'#{i}'), 'run_id': str(p.get('run_id') or ''),
                    'test_type': p.get('test_type') or 'full', 'env': p.get('env') or 'real'})
    return out


def merge_planned(runs, planned, warnings):
    """계획한 회차를 분모에 넣는다. 계획에 있는데 기록이 없으면 aborted (missing_record) 로 채운다.
    계획에 없는 eval 전체 공정 회차도 빼지 않고 남기며 경고한다 (시작한 회차를 분모에서 빼지 않음)."""
    by_id = {r['run_id']: r for r in runs}
    planned_ids = set()
    out = list(runs)
    for p in planned:
        rid = p['run_id']
        if rid and rid in by_id:
            by_id[rid]['planned_slot'] = p['slot']
            planned_ids.add(rid)
            continue
        warnings.append(f"계획 회차 {p['slot']} ({rid or 'run_id 없음'}) 의 기록이 없음 → aborted (missing_record) 로 분모에 넣음")
        out.append({
            'run_id': rid or f"planned:{p['slot']}", 'planned_slot': p['slot'], 'run_kind': 'eval',
            'test_type': p['test_type'], 'env': p['env'], 'mission_version': '', 'input_source': '',
            'outcome': 'aborted', 'fail_stage': '', 'reason': 'missing_record (계획한 회차의 기록 없음)',
            'missing_end': True, 'missing_record': True, 'interventions': [], 'autonomous_success': False,
            'cycles': [], 'start': None, 't0': None, 't0_source': '', 't1': None, 'end': None, 'cycle_time_s': None,
            'cycle_time_estimated': False, 'duration_s': None, 'wall_start': '', 'wall_end': '',
            'instruction_text': '', 'params': {}, 'start_record': None, 'end_record': None})
    for r in runs:
        if r.get('run_kind') == 'eval' and r.get('test_type') == 'full' and r['run_id'] not in planned_ids:
            warnings.append(f"계획에 없는 eval 전체 공정 회차 {r['run_id']} — 분모에 넣음 (계획표를 고치거나 relabel 로 정정)")
    return out


PLACEMENT_COLUMNS = ('run_id', 'target', 'measured_x_mm', 'measured_y_mm', 'error_mm', 'measured_by', 'photo')


def load_placement(path, warnings):
    """placement.csv (사람 실측, 명세 11절): run_id,target,measured_x_mm,measured_y_mm,error_mm,measured_by,photo.
    target = 기준점 이름 (예: bin_can_center), measured_x/y = 기준점에서 놓인 물품 바닥 중심까지 [mm],
    error_mm = √(x² + y²) 또는 직접 잰 거리, photo = 위에서 찍은 사진 경로. 돌려줌: {run_id: 행}."""
    import csv
    out = {}
    with open(path, encoding='utf-8', newline='') as f:
        rd = csv.DictReader(f)
        missing = [c for c in PLACEMENT_COLUMNS if c not in (rd.fieldnames or [])]
        if missing:
            raise ValueError(f'{path}: 열 없음 {missing} (필요: {",".join(PLACEMENT_COLUMNS)})')
        for n, row in enumerate(rd, 2):
            rid = (row.get('run_id') or '').strip()
            try:
                row['error_mm'] = float(row['error_mm'])
            except (TypeError, ValueError):
                warnings.append(f'{path}:{n} error_mm 가 숫자가 아님 ({row.get("error_mm")!r}) — 건너뜀')
                continue
            if rid in out:
                warnings.append(f'{path}:{n} {rid} 실측이 두 번 — 마지막 행을 씀')
            out[rid] = row
    return out


def apply_placement(runs, rows, tol_mm):
    """success 회차에 배치 실측을 붙인다. 오차 > 허용이면 fail (fail_stage PLACEMENT, 원래 outcome 은 outcome_logged),
    실측이 없으면 placement_status = unconfirmed_placement, 허용 오차가 TBD 면 tolerance_tbd."""
    out = []
    for r in runs:
        r = dict(r)
        row = rows.get(r['run_id'])
        if row is not None:
            r['placement'] = row
        if r['outcome'] == 'success':
            if row is None:
                r['placement_status'] = 'unconfirmed_placement'
            elif tol_mm is None:
                r['placement_status'] = 'tolerance_tbd'
            elif row['error_mm'] > tol_mm:
                r.update(placement_status='over_tolerance', outcome_logged='success', outcome='fail',
                         fail_stage='PLACEMENT', autonomous_success=False,
                         reason=f"배치 오차 {row['error_mm']:.1f} mm > 허용 {tol_mm} mm (사람 실측)")
            else:
                r['placement_status'] = 'ok'
        out.append(r)
    return out


def wall_naive(text):
    """'%Y-%m-%dT%H:%M:%S%z' → 현지 naive datetime (앞 19 자). 못 읽으면 None."""
    try:
        return _dt.datetime.strptime((text or '')[:19], '%Y-%m-%dT%H:%M:%S')
    except ValueError:
        return None


def wall_epoch(text):
    """'%Y-%m-%dT%H:%M:%S%z' → epoch 초. 못 읽으면 None."""
    try:
        return _dt.datetime.strptime(text or '', '%Y-%m-%dT%H:%M:%S%z').timestamp()
    except ValueError:
        return None


def load_say_inputs(root, warnings=None):
    """회차 폴더 say_log.jsonl (sim/say.py) 의 지시 입력 시각 t_input (벽시계 epoch). 회차마다 가장 이른 값.
    decision 이 sent 인 줄만 (그 지시가 회차를 시작함). t_input 이 없는 예전 기록은 쓰지 않는다."""
    out = {}
    for f in sorted(glob.glob(os.path.join(root, '*', 'say_log.jsonl'))):
        for d in read_jsonl(f, warnings):
            rid, t = d.get('run_id'), _num(d.get('t_input'))
            if rid and t is not None and str(d.get('decision', '')).startswith('sent'):
                out[rid] = min(out.get(rid, t), t)
    return out
