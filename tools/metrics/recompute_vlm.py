#!/usr/bin/env python3
"""VLM 대상 선택·보류 재계산 (발제: 다른 팀원이 bag 의 원출력으로 판정을 다시 계산, 최종 메시지 재생은 불인정).

입력: mission run_log 의 vlm_select 기록 — bag /mission/run_log (없으면 회차 폴더 <run_id>/mission.jsonl).
모델은 다시 돌리지 않는다. 기록된 원출력(raw_output) 부터 mission·vlm_verifier 와 **같은 코드**로 다시 계산한다:
  1) raw_output → vlm_core.parse_select (vlm_verifier 가 쓰는 함수를 import, 영상에 그린 번호 marked_ids 기준)
  2) 기록된 후보 위치·반사 필터 설정 → reflection_check · select_conflict(filter_conflict + 깊이 없음) ·
     robot_inside_arena → decide_select · require_marked (perception_master 와 같은 C++ 함수,
     ros2 run recycle_mission vlm_recompute 에 stdin/stdout JSON 줄로 넣는다)
  3) 기록된 vlm_verdict·vlm_id · final_action·selected_id·hold_reason · 통과/제외 후보(dropped, edge_dist_m) ·
     filter_conflict · robot_in_arena 와 대조

  source /opt/ros/lyrical/setup.bash && source ~/lv3_ws/install/setup.bash     # vlm_recompute (recycle_mission)
  python3 tools/metrics/recompute_vlm.py <bag>                          # bag /mission/run_log
  python3 tools/metrics/recompute_vlm.py <bag> --runs <뿌리|회차 폴더>     # bag 에 기록이 없으면 폴더
  python3 tools/metrics/recompute_vlm.py <회차 폴더 | mission.jsonl | 뿌리> [--json | --out r.md]

반사 필터 설정(다각형·여유·바닥 검사·no_depth_hold_frames·로봇 위치)이 기록에 없는 옛 기록은 mission.yaml
(--params, 기본: 설치된 recycle_mission 의 config, 없으면 저장소) 값을 넣고 "부분 재계산" 으로 적는다.
다각형은 기록된 polygon_sha256 과 같을 때만 쓴다.
종료 코드: 0 = 불일치 없음, 1 = 불일치 있음 (재계산 실패 줄 포함), 2 = 입력 없음 (vlm_select 기록 없음 ·
bag 을 읽지 못함 · vlm_recompute 실행 파일 없음).
"""
import argparse
import collections
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
# vlm_verifier 와 같은 parse_select (복사하지 않고 저장소의 것을 import — 체크아웃한 커밋의 코드)
import runrec  # noqa: E402
# 패키지 폴더는 ros2/ 아래 깊이와 무관하게 찾는다 (묶음 폴더 ros2/perception/... 등)
sys.path.insert(0, runrec.find_ros2_pkg(REPO, 'recycle_perception_py') or os.path.join(REPO, 'ros2', 'recycle_perception_py'))
from recycle_perception_py import vlm_core  # noqa: E402

REPO_PARAMS = os.path.join(runrec.find_ros2_pkg(REPO, 'recycle_mission') or os.path.join(REPO, 'ros2', 'recycle_mission'),
                           'config', 'mission.yaml')
RECOMPUTE, PARTIAL = '재계산', '부분 재계산'
# 기록은 위치·edge_dist_m 을 소수 4 자리 (0.1 mm) 로 남긴다 → 다시 계산한 경계 거리 허용 차 [m]
EDGE_TOL = 5e-4


def find_vlm_recompute(explicit=None):
    """vlm_recompute 실행 파일: --exe, $VLM_RECOMPUTE, PATH, $AMENT_PREFIX_PATH/lib/recycle_mission/."""
    for c in (explicit, os.environ.get('VLM_RECOMPUTE'), shutil.which('vlm_recompute')):
        if c and os.path.isfile(c) and os.access(c, os.X_OK):
            return c
    for prefix in (os.environ.get('AMENT_PREFIX_PATH') or '').split(os.pathsep):
        c = os.path.join(prefix, 'lib', 'recycle_mission', 'vlm_recompute')
        if prefix and os.path.isfile(c) and os.access(c, os.X_OK):
            return c
    return None


def default_params():
    """mission.yaml: 설치된 recycle_mission share, 없으면 저장소."""
    for prefix in (os.environ.get('AMENT_PREFIX_PATH') or '').split(os.pathsep):
        c = os.path.join(prefix, 'share', 'recycle_mission', 'config', 'mission.yaml')
        if prefix and os.path.isfile(c):
            return c
    return REPO_PARAMS


def load_select_params(path):
    """mission.yaml 의 perception_master.ros__parameters.vlm_select (3 Master 분리 뒤).
    옛 파일 (mission_manager 구역에 있던 때) 도 읽는다. 없거나 못 읽으면 None."""
    try:
        import yaml
        with open(path, encoding='utf-8') as f:
            got = yaml.safe_load(f) or {}
    except (OSError, ImportError, ValueError):
        return None
    for node in ('perception_master', 'mission_manager'):
        sel = ((got.get(node) or {}).get('ros__parameters') or {}).get('vlm_select')
        if sel:
            return sel
    return None


def polygon_sha256(flat):
    """mission 의 polygon_sha256 과 같은 문자열 (C++ ostream precision 17 = %.17g, 값마다 ',')."""
    return hashlib.sha256(''.join(f'{float(v):.17g},' for v in flat).encode()).hexdigest()


def fill_from_params(rec, sel):
    """옛 기록에 없는 반사 필터 설정을 mission.yaml 값으로 채운 사본과 채운 항목·경고. 다각형은 sha 가 같을 때만."""
    rec = json.loads(json.dumps(rec))
    arena = rec.setdefault('arena', {})
    filled, warns = [], []
    if sel is None:
        return rec, filled, warns
    a = sel.get('arena') or {}
    fc = sel.get('floor_check') or {}
    if 'polygon' not in arena:
        sha = arena.get('polygon_sha256', '')
        if not sha:
            arena['enabled'] = False  # 기록 당시 반사 필터 꺼짐 (sha 는 켰을 때만 남음)
        elif polygon_sha256(a.get('polygon') or []) == sha:
            arena['enabled'] = True
            arena['polygon'] = list(a.get('polygon') or [])
            filled.append('arena.polygon (sha256 일치)')
        else:
            warns.append('기록의 polygon_sha256 이 설정 파일 다각형과 다름 → 반사 필터는 기록된 제외 목록을 그대로 씀')
    if 'floor_check' not in arena and ('polygon' in arena or arena.get('enabled') is False):
        arena.update(floor_check=bool(fc.get('enabled', False)), min_z_m=fc.get('min_z_m', -0.05),
                     max_z_m=fc.get('max_z_m', 0.20))
        filled.append('arena.floor_check')
    if 'no_depth_hold_frames' not in rec and sel.get('no_depth_hold_frames'):
        rec['no_depth_hold_frames'] = int(sel['no_depth_hold_frames'])
        filled.append('no_depth_hold_frames')
    return rec, filled, warns


# ---------------- 입력 ----------------

def select_records(records):
    return [d for d in records if isinstance(d, dict) and d.get('type') == 'vlm_select']


def is_bag(path):
    return os.path.isdir(path) and os.path.isfile(os.path.join(path, 'metadata.yaml'))


def folder_records(path, warnings):
    """mission.jsonl 파일 · 회차 폴더 · 뿌리 → 기록 줄."""
    if os.path.isfile(path):
        return runrec.read_jsonl(path, warnings)
    one = os.path.join(path, 'mission.jsonl')
    if os.path.isfile(one):
        return runrec.read_jsonl(one, warnings)
    return runrec.load_records(path, warnings)


def bag_records(bag, warnings):
    """bag /mission/run_log 의 기록 줄. 읽지 못하면 None (경고에 사유)."""
    import replay_check  # rosbag2_py 는 read_bag 안에서 불러온다
    try:
        msgs, _ = replay_check.read_bag(bag, ('/mission/run_log',))
    except ImportError as e:
        warnings.append(f'rosbag2_py 를 쓸 수 없어 bag 을 읽지 못함 ({e}) — ROS 2 를 source 하거나 --runs 로 회차 폴더')
        return None
    except Exception as e:  # noqa: BLE001  (메타데이터 없음 등)
        warnings.append(f'bag 을 읽지 못함: {e}')
        return None
    out = []
    for m in msgs.get('/mission/run_log', []):
        try:
            d = json.loads(m.get('data', ''))
        except ValueError:
            warnings.append('run_log: JSON 아님 — 건너뜀')
            continue
        if isinstance(d, dict):
            out.append(d)
    return out


def load_inputs(src, runs=None, warnings=None):
    """(vlm_select 기록, 출처). bag 이면 /mission/run_log, 그 기록이 없으면 runs (회차 폴더)."""
    warnings = [] if warnings is None else warnings
    if src and is_bag(src):
        recs = select_records(bag_records(src, warnings) or [])
        if recs:
            return recs, 'bag /mission/run_log'
        if not runs:
            warnings.append('bag /mission/run_log 에 vlm_select 기록 없음 (--runs 로 회차 폴더를 주면 그것을 씀)')
            return [], ''
        warnings.append('bag 에 vlm_select 기록이 없어 회차 폴더 mission.jsonl 을 씀')
        src = runs
    elif runs and not src:
        src = runs
    if not src or not os.path.exists(src):
        warnings.append(f'입력 없음: {src}')
        return [], ''
    return select_records(folder_records(src, warnings)), f'폴더 {src}'


# ---------------- 재계산 ----------------

def parse_raw(rec):
    """기록된 원출력 → (verdict, id, reason) — vlm_verifier 와 같은 parse_select. VLM 에 묻지 못한 기록이면 None."""
    if rec.get('vlm_verdict') == 'none':
        return None
    return vlm_core.parse_select(rec.get('raw_output') or '', [int(i) for i in rec.get('marked_ids') or []])


def run_exe(exe, lines):
    """vlm_recompute 에 JSON 줄을 stdin 으로 → (출력 dict 목록, 오류 문자열)."""
    data = ''.join(json.dumps(x, ensure_ascii=False) + '\n' for x in lines)
    try:
        p = subprocess.run([exe, '-'], input=data, capture_output=True, text=True, timeout=300)
        if p.returncode != 0:
            return None, (p.stderr or p.stdout).strip()[:300]
        out = [json.loads(s) for s in p.stdout.splitlines() if s.strip()]
    except (OSError, subprocess.SubprocessError, ValueError) as e:
        return None, str(e)
    if len(out) != len(lines):
        return None, f'출력 줄 수 {len(out)} ≠ 입력 {len(lines)}'
    return out, ''


def _f(v):
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def _cands(items):
    """[{id, reason, edge_dist_m}] → {id: (reason, edge)}"""
    return {int(c.get('id', 0)): (c.get('reason', '') or '', _f(c.get('edge_dist_m'))) for c in items or []}


def compare(rec, parsed, out):
    """기록 ↔ 재계산 → (불일치 목록, 참고 목록)."""
    diffs, notes = [], []

    def eq(name, logged, got):
        if logged != got:
            diffs.append(f'{name}: 기록 {logged!r} ≠ 재계산 {got!r}')

    if parsed is not None:
        eq('vlm_verdict (parse_select)', rec.get('vlm_verdict'), parsed[0])
        eq('vlm_id (parse_select)', rec.get('vlm_id', -1), parsed[1])
    elif rec.get('vlm_verdict') != 'none':
        diffs.append(f"vlm_verdict: 기록 {rec.get('vlm_verdict')!r} 인데 원출력 재계산 불가")
    eq('final_action', rec.get('final_action'), out.get('final_action'))
    eq('selected_id', rec.get('selected_id', -1), out.get('selected_id'))
    eq('hold_reason', rec.get('hold_reason', ''), out.get('hold_reason'))
    # 반사 필터: 통과·제외 후보와 사유, 경계 거리
    logged_kept = _cands([dict(c, reason='') for c in rec.get('candidates') or []])
    logged_drop = _cands(rec.get('dropped'))
    got_kept, got_drop = _cands(out.get('kept')), _cands(out.get('dropped'))
    eq('통과 후보 id', sorted(logged_kept), sorted(got_kept))
    eq('제외 후보 (id: 사유)', {i: r for i, (r, _) in sorted(logged_drop.items())},
       {i: r for i, (r, _) in sorted(got_drop.items())})
    if out.get('status') == 'full':
        logged_all, got_all = {**logged_kept, **logged_drop}, {**got_kept, **got_drop}
        for i in sorted(set(logged_all) & set(got_all)):
            a, b = logged_all[i][1], got_all[i][1]
            if (a is None) != (b is None) or (a is not None and abs(a - b) > EDGE_TOL):
                diffs.append(f'후보 {i} edge_dist_m: 기록 {a} ≠ 재계산 {b}')
    logged_fc, got_fc = rec.get('filter_conflict', '') or '', out.get('filter_conflict', '') or ''
    if bool(logged_fc) != bool(got_fc):
        diffs.append(f'filter_conflict: 기록 {logged_fc!r} ≠ 재계산 {got_fc!r}')
    elif logged_fc != got_fc:
        notes.append(f'filter_conflict 문구 차이 (소수 자리): 기록 {logged_fc!r} / 재계산 {got_fc!r}')
    rin = out.get('robot_in_arena')
    if rin is not None:
        eq('robot_in_arena', (rec.get('arena') or {}).get('robot_in_arena', True), rin)
    return diffs, notes


def recompute(records, exe, params=None):
    """vlm_select 기록 → 결과 목록 [{run_id, t, status, method, diffs, notes, logged, recomputed}], 경고."""
    warnings = []
    sel = load_select_params(params or default_params())
    lines, prep = [], []
    for rec in records:
        filled_rec, filled, warns = fill_from_params(rec, sel)
        parsed = parse_raw(rec)
        vlm = None if parsed is None else {'verdict': parsed[0], 'id': parsed[1], 'reason': parsed[2]}
        lines.append({'record': filled_rec, 'vlm': vlm})
        prep.append((rec, parsed, filled, warns))
    outs, err = run_exe(exe, lines) if lines else ([], '')
    if outs is None:
        warnings.append(f'vlm_recompute 실행 실패: {err}')
        outs = [{'ok': False, 'error': err}] * len(lines)
    results = []
    for (rec, parsed, filled, warns), out in zip(prep, outs):
        r = {'run_id': rec.get('run_id', ''), 't': rec.get('t'), 'test_type': rec.get('test_type', ''),
             'logged': {k: rec.get(k) for k in ('vlm_verdict', 'vlm_id', 'final_action', 'selected_id', 'hold_reason')},
             'recomputed': {}, 'diffs': [], 'notes': list(warns)}
        if not out.get('ok'):
            r.update(status='error', method=RECOMPUTE, diffs=[f"재계산 실패: {out.get('error')}"])
            results.append(r)
            continue
        diffs, notes = compare(rec, parsed, out)
        partial = out.get('status') != 'full' or bool(filled)
        if filled:
            notes.append('기록에 없어 설정 파일 값 사용: ' + ', '.join(filled))
        r.update(status='mismatch' if diffs else 'match', method=PARTIAL if partial else RECOMPUTE, diffs=diffs,
                 notes=r['notes'] + notes + list(out.get('notes') or []),
                 recomputed={'vlm_verdict': parsed[0] if parsed else 'none', 'vlm_id': parsed[1] if parsed else -1,
                             **{k: out.get(k) for k in ('final_action', 'selected_id', 'hold_reason')}})
        results.append(r)
    return results, warnings


def counts(results):
    return dict(collections.Counter(r['status'] for r in results))


def any_bad(results):
    return any(r['status'] in ('mismatch', 'error') for r in results)


def _num_t(t):
    return f'{t:.3f}' if isinstance(t, (int, float)) and math.isfinite(t) else '-'


def render_md(results, source, warnings):
    c = counts(results)
    L = [f'# VLM 선택·보류 재계산 — {source}', '',
         f"- 기록 {len(results)} · 일치 {c.get('match', 0)} · **불일치 {c.get('mismatch', 0)}** · 실패 {c.get('error', 0)}",
         '- 원출력 → vlm_core.parse_select → (반사 필터·충돌·decide_select·require_marked = ros2 run recycle_mission '
         'vlm_recompute). 모델 재추론은 하지 않는다.', '',
         '| 회차 | t | 기록 (vlm_verdict → 행동 / 사유) | 재계산 | 방식 | 일치 | 비고 |', '|---|---|---|---|---|---|---|']
    for r in results:
        lg, rc = r['logged'], r['recomputed']
        m = {'match': '✓', 'mismatch': '**✗**', 'error': '—'}[r['status']]
        a = f"{lg.get('vlm_verdict')} → {lg.get('final_action')} / {lg.get('hold_reason') or '-'}"
        b = f"{rc.get('vlm_verdict')} → {rc.get('final_action')} / {rc.get('hold_reason') or '-'}" if rc else '-'
        note = '; '.join(r['diffs'] + r['notes'])
        L.append(f"| {r['run_id']} | {_num_t(r['t'])} | {a} | {b} | {r['method']} | {m} | {note} |")
    if warnings:
        L += ['', '## 경고', ''] + [f'- {w}' for w in warnings]
    return '\n'.join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description='VLM 선택·보류 재계산 (run_log vlm_select 원출력 → 같은 판단 코드)')
    ap.add_argument('src', nargs='?', help='bag 폴더 · 회차 폴더 · mission.jsonl · 회차 뿌리')
    ap.add_argument('--runs', help='bag 에 vlm_select 기록이 없을 때 쓸 회차 폴더·뿌리')
    ap.add_argument('--params', help='옛 기록에 없는 반사 필터 설정을 읽을 mission.yaml (기본: 설치된 recycle_mission)')
    ap.add_argument('--exe', help='vlm_recompute 실행 파일 (기본: 설치된 recycle_mission)')
    ap.add_argument('--json', action='store_true', help='결과를 JSON 으로 출력')
    ap.add_argument('--out', help='결과 파일 (.json 이면 JSON, 그 밖은 Markdown)')
    a = ap.parse_args(argv)
    warnings = []
    src = os.path.expanduser(a.src) if a.src else None
    runs = os.path.expanduser(a.runs) if a.runs else None
    records, source = load_inputs(src, runs, warnings)
    if not records:
        print('recompute_vlm: vlm_select 기록 없음 — ' + ('; '.join(warnings) or '입력을 주세요'), file=sys.stderr)
        return 2
    exe = find_vlm_recompute(a.exe)
    if not exe:
        print('recompute_vlm: vlm_recompute 실행 파일 없음 (recycle_mission 빌드 후 install/setup.bash 를 source, '
              '또는 --exe)', file=sys.stderr)
        return 2
    results, w2 = recompute(records, exe, a.params)
    warnings += w2
    doc = {'source': source, 'exe': exe, 'counts': counts(results), 'results': results, 'warnings': warnings}
    md = render_md(results, source, warnings)
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            if a.out.endswith('.json'):
                json.dump(doc, f, ensure_ascii=False, indent=2)
            else:
                f.write(md + '\n')
    print(json.dumps(doc, ensure_ascii=False, indent=1) if a.json else md)
    return 1 if any_bad(results) else 0


if __name__ == '__main__':
    sys.exit(main())
