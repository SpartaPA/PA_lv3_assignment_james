#!/usr/bin/env python3
"""회차 폴더에서 공정 지표 계산 (ROS 불필요 — 노트북에서 회차 폴더만 받아 실행).

  python3 tools/metrics/metrics.py ~/lv3_runs                              # 평가(eval) 회차만, 표준 출력에 Markdown
  python3 tools/metrics/metrics.py ~/lv3_runs --out report.md               # 파일로 (.json 이면 JSON)
  python3 tools/metrics/metrics.py ~/lv3_runs --since 2026-12-05 --until 2026-12-06T18:00
  python3 tools/metrics/metrics.py ~/lv3_runs --kind all                    # 연습 포함 (평가 지표로 쓰지 말 것)
  python3 tools/metrics/metrics.py ~/lv3_runs --expect-commit 59da243 --repo ~/git/.../PA_lv3_assignment_james

계산 (project3overview ⑩·5절 평가표, docs/mission_spec_v1.md 10·11절, docs/test_plan_v1.md E1):
  자율 성공률 = 개입 0 건인 success 회차 ÷ 시작한 전체 공정(test_type=full) 회차 전부
                (fail·unconfirmed·no_target·aborted·node_shutdown·run_end 없음·hold·cycle_limit 모두 분모에 남김)
  사이클 타임 = t0 (최초 지시 입력 = run_start.instruction.received) → t1 (run_end.end = COMPLETE 또는 중단) [s]
  처리량     = 자율 완료 지시 수 ÷ 전체 공정 평가 회차 사이클 타임 합 [건/h]
단위 시험(test_type=unit_*)은 전체 공정 성공률의 분자·분모에서 모두 빼고 따로 센다.
실물(real)·시뮬레이션(sim)·오프라인(offline) 결과는 합산하지 않고 env 별로 따로 낸다.
relabel.jsonl 정정은 원본 위에 적용하고 보고서에 전부 적는다 (원본 파일은 고치지 않는다).
"""
import argparse
import collections
import datetime as _dt
import hashlib
import json
import os
import statistics
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import runrec  # noqa: E402

FULL = 'full'


def _stats(values):
    v = [x for x in values if x is not None]
    if not v:
        return None
    return {'n': len(v), 'mean': statistics.fmean(v), 'median': statistics.median(v), 'min': min(v), 'max': max(v),
            'sum': sum(v)}


def select_runs(runs, kind='eval', since=None, until=None, env=None):
    """집계 대상 고르기. kind='all' 이면 종류 무관. since/until 은 회차 시작 현지 시각 (naive datetime).
    돌려줌: (고른 회차, 뺀 회차 [(회차, 사유)])."""
    chosen, dropped = [], []
    for r in runs:
        w = runrec.run_wall_start(r)
        if kind != 'all' and r.get('run_kind') != kind:
            dropped.append((r, f'run_kind={r.get("run_kind")}'))
        elif env and r.get('env') != env:
            dropped.append((r, f'env={r.get("env")}'))
        elif (since or until) and w is None:
            dropped.append((r, '시작 시각 모름 (기간 필터)'))
        elif since and w < since:
            dropped.append((r, '기간 전'))
        elif until and w > until:
            dropped.append((r, '기간 후'))
        elif r.get('void'):
            dropped.append((r, '무효 처리 (relabel)'))
        else:
            chosen.append(r)
    return chosen, dropped


def window_throughput(runs, window=None):
    """관측 시간당 완료 수 (발제 ⑩: 처리량 = 관측 시간당 완료 수). window = (시작, 끝) 현지 naive datetime.
    없으면 첫 회차 시작 → 마지막 회차 끝 (벽시계). 창 안에서 끝난 자율 성공만 센다."""
    def end_of(r):
        e = runrec.wall_naive(r.get('wall_end'))
        if e is None and r.get('cycle_time_s') is not None:
            s = runrec.wall_naive(r.get('wall_start'))
            e = s + _dt.timedelta(seconds=r['cycle_time_s']) if s else None
        return e
    source = 'given'
    if window is None:
        starts = [runrec.wall_naive(r.get('wall_start')) for r in runs]
        ends = [end_of(r) for r in runs]
        starts, ends = [x for x in starts if x], [x for x in ends if x]
        if not starts or not ends:
            return {'source': 'none', 'start': None, 'end': None, 'hours': None, 'completed': 0, 'per_hour': None}
        window, source = (min(starts), max(ends)), 'first_start_to_last_end'
    w0, w1 = window
    hours = (w1 - w0).total_seconds() / 3600.0
    done = [r['run_id'] for r in runs if r['autonomous_success'] and end_of(r) and w0 <= end_of(r) <= w1]
    return {'source': source, 'start': w0.isoformat(), 'end': w1.isoformat(), 'hours': hours,
            'completed': len(done), 'per_hour': (len(done) / hours) if hours > 0 else None}


def full_process_metrics(runs, window=None, warnings=None):
    """전체 공정 회차 지표. runs = 이미 고른 같은 env 의 test_type=full 회차."""
    n = len(runs)
    outcomes = collections.Counter(r['outcome'] for r in runs)
    auto = [r for r in runs if r['autonomous_success']]
    with_iv = [r for r in runs if r['interventions']]
    iv_kinds = collections.Counter(iv.get('kind', '') for r in runs for iv in r['interventions'])
    fail_stages = collections.Counter(
        f"{r['outcome']}{'(개입)' if r['outcome'] == 'success' else ''} @ {r.get('fail_stage') or '-'}"
        for r in runs if not r['autonomous_success'])
    times = [r['cycle_time_s'] for r in runs]
    known = [t for t in times if t is not None]
    total_s = sum(known)
    estimated = [r['run_id'] for r in runs if r['cycle_time_estimated'] and r['cycle_time_s'] is not None]
    unknown = [r['run_id'] for r in runs if r['cycle_time_s'] is None]
    items = sum(int((r.get('end_record') or {}).get('succeeded') or 0) for r in auto)
    hours = total_s / 3600.0
    cycles = [c for r in runs for c in r['cycles']]
    cyc_fail = collections.Counter()
    for c in cycles:
        if c.get('result') not in ('success', 'ok'):
            bad = [s for s in (c.get('stages') or []) if s.get('result') not in ('ok', 'success', 'done', '')]
            cyc_fail[(bad[0] if bad else (c.get('stages') or [{}])[-1]).get('name', '?')] += 1
    retries = 0
    for c in cycles:
        try:
            retries += int(c.get('attempt') or 1) > 1
        except (TypeError, ValueError):
            if warnings is not None:
                warnings.append(f"{c.get('run_id')}: cycle attempt 가 숫자가 아님 ({c.get('attempt')!r}) — 재시도 집계에서 뺌")
    return {
        'started': n,
        'outcomes': dict(outcomes),
        'autonomous_success': len(auto),
        'success_with_intervention': sum(1 for r in runs if r['outcome'] == 'success' and r['interventions']),
        'autonomous_success_rate': (len(auto) / n) if n else None,
        'missing_run_end': [r['run_id'] for r in runs if r['missing_end']],
        'runs_with_intervention': len(with_iv),
        'interventions_total': sum(len(r['interventions']) for r in runs),
        'intervention_kinds': dict(iv_kinds),
        'fail_stages': dict(fail_stages),
        'cycle_time_s': _stats(times),
        't0_sources': dict(collections.Counter(r.get('t0_source') or '-' for r in runs)),
        'cycle_time_unknown': unknown,
        'cycle_time_lower_bound': estimated,
        'observed_time_s': total_s,
        'throughput_per_hour': (len(auto) / hours) if hours > 0 else None,
        'throughput_per_min': (len(auto) / (total_s / 60.0)) if total_s > 0 else None,
        'items_autonomous': items,
        'items_per_hour': (items / hours) if hours > 0 else None,
        'throughput_window': window_throughput(runs, window),
        'placement': placement_summary(runs),
        'planned_missing_record': [r['run_id'] for r in runs if r.get('missing_record')],
        'cycles': {'total': len(cycles), 'success': sum(1 for c in cycles if c.get('result') in ('success', 'ok')),
                   'retry_attempts': retries, 'fail_at_stage': dict(cyc_fail)},
    }


def placement_summary(runs):
    """성공 회차 배치 오차 [mm] (사람 실측 placement.csv) 와 판정 상태별 회차."""
    errs = [r['placement']['error_mm'] for r in runs
            if r['outcome'] == 'success' and r.get('placement') is not None]
    status = collections.defaultdict(list)
    for r in runs:
        if r.get('placement_status'):
            status[r['placement_status']].append(r['run_id'])
    return {'error_mm': _stats(errs), 'status': dict(status)}


def vlm_counts(root, runs, warnings):
    """vlm_log.jsonl (노드 기록, 참고용): VLM 답별 개수. vlm_verdict = select | ambiguous | absent | unmarked | error
    (select 외는 보류), vlm_hold_reason 은 VLM 답 기준 보류 사유 (개수만 셈). 예전 이름 verdict·hold_reason 도 읽는다.
    채점(최종 행동·보류 사유)은 mission run_log 의 vlm_select 기록 기준 — 시험 계획 U1."""
    verdicts, answers, accepted, n, reasons = collections.Counter(), collections.Counter(), 0, 0, 0
    for r in runs:
        for d in runrec.read_jsonl(runrec.run_files(root, r['run_id'], 'vlm_log.jsonl'), None):
            n += 1
            v = d.get('vlm_verdict') or d.get('verdict')
            if v:
                verdicts[v] += 1
            reasons += bool(d.get('vlm_hold_reason') or d.get('hold_reason'))
            answers[d.get('answer', '?')] += 1
            accepted += bool(d.get('accepted'))
    return {'records': n, 'verdicts': dict(verdicts), 'hold': sum(c for k, c in verdicts.items() if k != 'select'),
            'hold_with_reason': reasons, 'answers': dict(answers), 'accepted': accepted}


def vla_counts(root, runs):
    """vla.jsonl: 창 수, 걸음 판정 (accept/reject/hold/window_closed), 보낸 수, 창 결과 (reached/timeout/stopped/rejected)."""
    windows, steps, sent, results, gate = 0, collections.Counter(), 0, collections.Counter(), collections.Counter()
    for r in runs:
        for d in runrec.read_jsonl(runrec.run_files(root, r['run_id'], 'vla.jsonl'), None):
            t = d.get('type')
            if t == 'window_open':
                windows += 1
            elif t == 'step':
                steps[d.get('verdict', '?')] += 1
                sent += bool(d.get('sent'))
            elif t == 'result':
                results[d.get('outcome', '?')] += 1
            elif t == 'gate':
                gate[f"{d.get('channel', '?')}:{d.get('gate_verdict', '?')}"] += 1
    return {'windows': windows, 'steps': dict(steps), 'sent': sent, 'results': dict(results), 'gate': dict(gate)}


def repo_path_for(param_path, repo):
    """기록된 파라미터 파일 경로 → 내 저장소 안 같은 파일 (못 찾으면 None).
    install/<pkg>/share/<pkg>/<rest> → ros2/ 아래 <pkg> 폴더 (깊이 무관)/<rest>,
    .../ros2/<rest> → ros2/<rest> (옛 회차의 평평한 /ros2/<pkg>/<rest> 는 <pkg> 폴더를 찾아서),
    .../sim/<rest> → sim/<rest>."""
    p = param_path.replace('\\', '/')
    cands = []

    def by_pkg(rest):  # '<pkg>/<나머지>' → ros2/ 아래 <pkg> 폴더/<나머지>
        pkg, _, sub = rest.partition('/')
        d = runrec.find_ros2_pkg(repo, pkg) if pkg and sub else None
        if d:
            cands.append(os.path.join(d, sub))

    if '/share/' in p:
        by_pkg(p.split('/share/', 1)[1])
    for anchor in ('/ros2/', '/sim/', '/tools/'):
        if anchor in p:
            rest = p.rsplit(anchor, 1)[1]
            cands.append(os.path.join(repo, anchor.strip('/'), rest))
            if anchor == '/ros2/':
                by_pkg(rest)
    return next((c for c in cands if os.path.isfile(c)), None)


def sha256_of(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(65536), b''):
            h.update(chunk)
    return h.hexdigest()


def repo_head(repo):
    try:
        out = subprocess.run(['git', '-C', repo, 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=10)
        return out.stdout.strip() if out.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


def param_check(runs, expect_commit=None, repo=None):
    """설정 지문 대조: 회차마다 run_start.params.git_commit · git_dirty · effective_sha256 · 파일 sha256.
    expect_commit (앞부분만 써도 됨) 또는 repo (내 저장소 HEAD·파일) 와 다르면 mismatch."""
    head = repo_head(repo) if repo else None
    expect = expect_commit or head
    rows, problems = [], []
    for r in runs:
        p = r.get('params') or {}
        commit, dirty = p.get('git_commit', 'unknown'), p.get('git_dirty', 'unknown')
        row = {'run_id': r['run_id'], 'git_commit': commit, 'git_dirty': dirty,
               'effective_sha256': p.get('effective_sha256', ''), 'files': []}
        if not p:
            problems.append(f"{r['run_id']}: run_start 에 params 없음")
        if commit in ('unknown', '', None):
            problems.append(f"{r['run_id']}: git_commit unknown — 회차 표에 손으로 적은 커밋과 대조할 것")
        elif expect and not commit.startswith(expect) and not expect.startswith(commit):
            problems.append(f"{r['run_id']}: git_commit {commit[:12]} ≠ 기대 {expect[:12]}")
        if dirty == 'dirty':
            problems.append(f"{r['run_id']}: git_dirty=dirty — 커밋 안 된 변경으로 실행 (같은 결과 재현 보장 못 함)")
        for f in p.get('files') or []:
            fr = {'path': f.get('path'), 'sha256': f.get('sha256'), 'repo_path': None, 'match': None}
            if repo:
                rp = repo_path_for(f.get('path') or '', repo)
                fr['repo_path'] = rp
                if rp:
                    fr['match'] = sha256_of(rp) == f.get('sha256')
                    if not fr['match']:
                        problems.append(f"{r['run_id']}: {os.path.basename(rp)} sha256 이 기록과 다름")
                else:
                    problems.append(f"{r['run_id']}: {f.get('path')} 를 저장소에서 찾지 못함")
            row['files'].append(fr)
        rows.append(row)
    effs = collections.Counter(row['effective_sha256'] for row in rows)
    return {'expect_commit': expect, 'repo_head': head, 'distinct_commits': sorted({row['git_commit'] for row in rows}),
            'distinct_effective_sha256': len(effs), 'runs': rows, 'problems': problems}


def compute(root, kind='eval', since=None, until=None, env=None, expect_commit=None, repo=None, window=None,
            planned=None, placement=None, config=None):
    """planned / placement: 파일 경로. 없으면 <root>/planned_runs.yaml · <root>/placement.csv 가 있으면 그것.
    window: (시작, 끝) 처리량 관측 시간 (현지 naive datetime). config: metrics.yaml 경로."""
    if not os.path.isdir(root):
        raise FileNotFoundError(f'회차 기록 뿌리 폴더가 없음: {root}')
    warnings = []
    cfg = runrec.load_config(config)
    raw = runrec.build_runs(runrec.load_records(root, warnings), warnings, runrec.load_say_inputs(root, warnings))
    relabels = runrec.load_relabels(root, warnings)
    runs, applied, rejected = runrec.apply_relabels(raw, relabels)
    planned = planned or (os.path.join(root, 'planned_runs.yaml')
                          if os.path.exists(os.path.join(root, 'planned_runs.yaml')) else None)
    placement = placement or (os.path.join(root, 'placement.csv')
                              if os.path.exists(os.path.join(root, 'placement.csv')) else None)
    rows = runrec.load_placement(placement, warnings) if placement else {}
    plan = runrec.load_planned(planned, warnings) if planned else None

    def finish(rs, warn):
        if plan is not None:
            rs = runrec.merge_planned(rs, plan, warn)
        return runrec.apply_placement(rs, rows, cfg['placement_tolerance_mm'])

    runs = finish(runs, warnings)
    raw = finish(raw, [])  # 정정 전 (경고는 위에서 한 번만)
    chosen, dropped = select_runs(runs, kind, since, until, env)
    raw_chosen, _ = select_runs(raw, kind, since, until, env)
    report = {
        'planned_file': planned or '', 'placement_file': placement or '',
        'placement_tolerance_mm': cfg['placement_tolerance_mm'],
        'window': [str(window[0]), str(window[1])] if window else None,
        'root': os.path.abspath(root), 'filter': {'kind': kind, 'since': str(since or ''), 'until': str(until or ''),
                                                  'env': env or ''},
        'runs_total': len(runs), 'runs_selected': len(chosen),
        'excluded': collections.Counter(why for _, why in dropped),
        'relabels_applied': applied, 'relabels_rejected': rejected, 'warnings': warnings, 'by_env': {},
        'denominator_relabels': [rl for rl in applied if rl.get('shrinks_denominator')],
    }
    report['excluded'] = dict(report['excluded'])
    for e in sorted({r.get('env') or '?' for r in chosen}):
        group = [r for r in chosen if (r.get('env') or '?') == e]
        full = [r for r in group if r.get('test_type') == FULL]
        unit = [r for r in group if r.get('test_type') != FULL]
        unit_tab = collections.defaultdict(collections.Counter)
        for r in unit:
            unit_tab[r.get('test_type') or '?'][r['outcome']] += 1
        report['by_env'][e] = {
            'full': full_process_metrics(full, window, warnings),
            'raw_rate': raw_rate([r for r in raw_chosen if (r.get('env') or '?') == e]),
            'unit': {k: dict(v) for k, v in sorted(unit_tab.items())},
            'vlm': vlm_counts(root, group, warnings),
            'vla': vla_counts(root, group),
            'runs': [run_row(r) for r in group],
        }
    report['params'] = param_check(chosen, expect_commit, repo)
    return report


def raw_rate(runs):
    """정정(relabel) 전 기록 그대로의 자율 성공률 (정정 후와 나란히 낸다)."""
    full = [r for r in runs if r.get('test_type') == FULL]
    auto = sum(1 for r in full if r['autonomous_success'])
    return {'autonomous_success': auto, 'started': len(full), 'rate': auto / len(full) if full else None}


def run_row(r):
    return {'run_id': r['run_id'], 'run_kind': r.get('run_kind'), 'test_type': r.get('test_type'),
            'env': r.get('env'), 'mission_version': r.get('mission_version'), 'outcome': r['outcome'],
            'fail_stage': r.get('fail_stage', ''), 'reason': r.get('reason', ''),
            'interventions': len(r['interventions']), 'autonomous_success': r['autonomous_success'],
            'cycle_time_s': r['cycle_time_s'], 'cycle_time_lower_bound': r['cycle_time_estimated'],
            't0_source': r.get('t0_source'), 'missing_run_end': r['missing_end'],
            'instruction': r.get('instruction_text', ''), 'relabeled': bool(r.get('relabels')),
            'planned_slot': r.get('planned_slot', ''), 'missing_record': bool(r.get('missing_record')),
            'placement_status': r.get('placement_status', ''),
            'placement_error_mm': (r.get('placement') or {}).get('error_mm'),
            'outcome_logged': r.get('outcome_logged', '')}


# ---------------- Markdown ----------------

def _f(v, fmt='{:.1f}', none='—'):
    return none if v is None else fmt.format(v)


def _counter(d):
    return ', '.join(f'{k} {v}' for k, v in sorted(d.items(), key=lambda kv: (-kv[1], kv[0]))) or '없음'


WINDOW_SOURCE = {'given': '--window 로 지정', 'first_start_to_last_end': '--window 없음 → 첫 회차 시작~마지막 회차 끝',
                 'none': '시각 기록 없음'}


def render_md(rep):
    L = [f"# 공정 지표 — {rep['root']}", '']
    flt = rep['filter']
    if flt['kind'] == 'eval':
        L.append('- **평가(eval) 회차만 집계.** 연습(practice) 회차는 기본으로 뺐다 (2-4: 연습은 평가 지표에 넣지 않음).')
    elif flt['kind'] == 'all':
        L.append('- ⚠ `--kind all`: 연습 회차가 섞여 있다. **평가 지표로 제출하지 말 것.**')
    else:
        L.append(f"- run_kind = {flt['kind']} 회차만.")
    if flt['since'] or flt['until']:
        L.append(f"- 기간: {flt['since'] or '처음'} ~ {flt['until'] or '끝'} (회차 시작 현지 시각)")
    if flt['env']:
        L.append(f"- env = {flt['env']} 만")
    if rep['denominator_relabels']:
        block = ['', '> ⚠ **경고: 정정(relabel)으로 eval 전체 공정 분모에서 빠진 회차가 있다.** '
                 '아래 자율 성공률은 정정 전·후를 함께 적는다.', '> ⑩: 실패 회차를 분모에서 빼면 불인정 — 사유를 확인할 것.']
        for rl in rep['denominator_relabels']:
            tag = '자율 성공' if rl.get('was_autonomous_success') else f"**{rl.get('original_outcome')} (자율 성공 아님)**"
            block.append(f"> - {rl.get('run_id')}: {rl.get('field')} {rl.get('from', '?')} → {rl.get('to')}, "
                         f"원래 결과 {tag}, 사유 \"{rl.get('reason', '')}\" ({rl.get('by') or '누가 모름'})")
        L[1:1] = block
    L.append(f"- 회차 전체 {rep['runs_total']} · 집계 {rep['runs_selected']} · 뺀 회차: {_counter(rep['excluded'])}")
    L.append('- 단위 시험(`unit_*`)은 전체 공정 성공률 분자·분모에서 뺐다. 실물·시뮬레이션·오프라인은 따로 낸다.')
    L.append(f"- 계획 회차: {rep['planned_file'] or '없음 (planned_runs.yaml 없음 — 시작한 eval 회차로 분모)'}"
             f" · 배치 실측: {rep['placement_file'] or '없음 (placement.csv)'}")
    L.append('')
    if rep['relabels_applied'] or rep['relabels_rejected']:
        L += ['## 정정 (relabel.jsonl, 원본은 그대로)', '', '| 회차 | 필드 | 전 → 후 | 사유 | 누가 | 적용 |', '|---|---|---|---|---|---|']
        for rl in rep['relabels_applied']:
            L.append(f"| {rl.get('run_id')} | {rl.get('field')} | {rl.get('from', '?')} → {rl.get('to')} | "
                     f"{rl.get('reason', '')} | {rl.get('by', '')} | 적용 |")
        for rl in rep['relabels_rejected']:
            L.append(f"| {rl.get('run_id')} | {rl.get('field')} | {rl.get('from', '?')} → {rl.get('to')} | "
                     f"{rl.get('reason', '')} | {rl.get('by', '')} | **거부**: {rl['rejected_reason']} |")
        L.append('')
    for env, g in rep['by_env'].items():
        m = g['full']
        L += [f'## env = {env}', '', '### 전체 공정 (test_type=full)', '']
        if not m['started']:
            L += ['전체 공정 회차 없음.', '']
        else:
            rate = m['autonomous_success_rate']
            tw = m['throughput_window']
            rr = g['raw_rate']
            pl = m['placement']
            L += ['| 지표 | 값 | 계산 |', '|---|---|---|',
                  f"| 자율 성공률 | **{m['autonomous_success']}/{m['started']} = {_f(rate * 100, '{:.0f}')} %** (정정 반영) · "
                  f"정정 전 {rr['autonomous_success']}/{rr['started']} = "
                  f"{_f(rr['rate'] * 100 if rr['rate'] is not None else None, '{:.0f}')} % | "
                  f"개입 0 건 success ÷ 시작한 전체 공정 회차 전부 |",
                  f"| 사이클 타임 | 평균 {_f((m['cycle_time_s'] or {}).get('mean'))} s · 중앙 "
                  f"{_f((m['cycle_time_s'] or {}).get('median'))} s · 최소 {_f((m['cycle_time_s'] or {}).get('min'))}"
                  f" · 최대 {_f((m['cycle_time_s'] or {}).get('max'))} s | t0 최초 지시 입력 → t1 COMPLETE·중단. "
                  f"t0 출처: {_counter(m['t0_sources'])} |",
                  f"| **처리량 (관측 시간)** | **{_f(tw['per_hour'], '{:.2f}')} 건/h** | 창 안에서 끝난 자율 완료 "
                  f"{tw['completed']} ÷ 관측 시간 {_f(tw['hours'], '{:.3f}')} h "
                  f"({tw['start'] or '?'} ~ {tw['end'] or '?'}, {WINDOW_SOURCE.get(tw['source'], tw['source'])}) |",
                  f"| 처리량 (사이클 합, 참고) | {_f(m['throughput_per_hour'], '{:.2f}')} 건/h "
                  f"({_f(m['throughput_per_min'], '{:.3f}')} 건/분) | 자율 완료 지시 {m['autonomous_success']} ÷ "
                  f"사이클 타임 합 {_f(m['observed_time_s'])} s (회차 사이 대기 시간 빠짐) |",
                  f"| 물품 처리량 | {_f(m['items_per_hour'], '{:.2f}')} 개/h | 자율 성공 회차의 성공 사이클 "
                  f"{m['items_autonomous']} 개 ÷ 같은 시간 |",
                  f"| 결과별 | {_counter(m['outcomes'])} | 모두 분모 |",
                  f"| 개입 | 회차 {m['runs_with_intervention']} · 건수 {m['interventions_total']} "
                  f"({_counter(m['intervention_kinds'])}) | 개입 있으면 success 도 자율 성공 아님 "
                  f"(해당 {m['success_with_intervention']}) |",
                  f"| 실패 단계 | {_counter(m['fail_stages'])} | run_end.outcome @ fail_stage (PLACEMENT = 배치 실측 초과) |",
                  f"| 배치 오차 (성공 회차) | 평균 {_f((pl['error_mm'] or {}).get('mean'))} mm · 최대 "
                  f"{_f((pl['error_mm'] or {}).get('max'))} mm (n={(pl['error_mm'] or {}).get('n', 0)}) | "
                  f"placement.csv 사람 실측, 허용 {_f(rep['placement_tolerance_mm'], '{} mm', 'TBD')} |",
                  f"| 사이클 (물품) | {m['cycles']['success']}/{m['cycles']['total']} 성공 · 재시도 "
                  f"{m['cycles']['retry_attempts']} · 실패 단계 {_counter(m['cycles']['fail_at_stage'])} | cycle 줄 |",
                  '']
            if m['planned_missing_record']:
                L.append(f"- ⚠ 계획했는데 기록 없음 (aborted·missing_record 로 분모에 넣음): "
                         f"{', '.join(m['planned_missing_record'])}")
            st = pl['status']
            if st.get('unconfirmed_placement'):
                L.append(f"- ⚠ 배치 실측 없음 (unconfirmed_placement, 명세 11절: 판정은 사람 실측): "
                         f"{', '.join(st['unconfirmed_placement'])} — placement.csv 에 적을 것")
            if st.get('tolerance_tbd'):
                L.append(f"- ⚠ 허용 오차 TBD 라 초과 여부를 판정하지 않음: {', '.join(st['tolerance_tbd'])}"
                         f" (tools/metrics/metrics.yaml placement_tolerance_mm)")
            if st.get('over_tolerance'):
                L.append(f"- 배치 오차 초과로 success → fail: {', '.join(st['over_tolerance'])}")
            if m['missing_run_end']:
                L.append(f"- run_end 없음 (aborted 로 분모에 남김): {', '.join(m['missing_run_end'])}")
            if m['cycle_time_lower_bound']:
                L.append(f"- 사이클 타임 하한 추정 (run_end 없음, 마지막 기록 시각까지): "
                         f"{', '.join(m['cycle_time_lower_bound'])} — 처리량은 과대평가될 수 있음")
            if m['cycle_time_unknown']:
                L.append(f"- 사이클 타임 측정 불가 (합에서 빠짐): {', '.join(m['cycle_time_unknown'])}")
            L.append('')
        if g['unit']:
            L += ['### 단위 시험 (전체 공정 성공률에 넣지 않음)', '', '| test_type | 결과별 |', '|---|---|']
            L += [f'| {k} | {_counter(v)} |' for k, v in g['unit'].items()]
            L.append('')
        v = g['vlm']
        L += ['### VLM', '', f"- 기록 {v['records']} 건, accepted {v['accepted']}",
              f"- 판단 verdict: {_counter(v['verdicts']) if v['verdicts'] else '기록에 verdict 없음 (보류 형식 연결 전)'}"
              f" · 보류(ambiguous+absent) {v['hold']} · 보류 사유 기록 {v['hold_with_reason']}",
              f"- 답 라벨: {_counter(v['answers'])}", '']
        a = g['vla']
        L += ['### VLA', '', f"- 창 {a['windows']} · 걸음 판정 {_counter(a['steps'])} · 보냄 {a['sent']}",
              f"- 창 결과: {_counter(a['results'])} (reached = 접근 완료)",
              f"- Gate 응답: {_counter(a['gate'])}", '']
        L += ['### 회차별', '', '| 회차 | 종류 | 결과 | 단계 | 개입 | 자율 성공 | 사이클 타임 [s] | 지시 |',
              '|---|---|---|---|---|---|---|---|']
        for r in g['runs']:
            ct = _f(r['cycle_time_s']) + (' (하한)' if r['cycle_time_lower_bound'] else '')
            note = ' (기록 없음)' if r['missing_record'] else ' (run_end 없음)' if r['missing_run_end'] else ''
            if r['outcome_logged']:
                note += f" (기록 {r['outcome_logged']}, 배치 {_f(r['placement_error_mm'])} mm)"
            elif r['placement_status'] == 'unconfirmed_placement':
                note += ' (배치 실측 없음)'
            L.append(f"| {r['run_id']} | {r['test_type']} | {r['outcome']}{note}"
                     f"{' ✎' if r['relabeled'] else ''} | {r['fail_stage'] or ''} | {r['interventions']} | "
                     f"{'예' if r['autonomous_success'] else '아니오'} | {ct} | {r['instruction']} |")
        L.append('')
    p = rep['params']
    L += ['## 설정 지문 (재현 전 확인)', '',
          f"- 기대 커밋: {p['expect_commit'] or '(지정 안 함 — --expect-commit 또는 --repo)'}",
          f"- 회차들의 git_commit: {', '.join(c[:12] for c in p['distinct_commits']) or '없음'}"
          f" · effective_sha256 종류 {p['distinct_effective_sha256']}"]
    L += [f'- ⚠ {x}' for x in p['problems']] or ['- 문제 없음']
    L.append('')
    if rep['warnings']:
        L += ['## 경고', ''] + [f'- {w}' for w in rep['warnings']] + ['']
    return '\n'.join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description='회차 폴더에서 자율 성공률·사이클 타임·처리량 계산')
    ap.add_argument('root', help='회차 기록 뿌리 폴더 (예: ~/lv3_runs, $LV3_RUN_DIR)')
    ap.add_argument('--kind', default='eval', help='eval (기본) | practice | all')
    ap.add_argument('--since', help='회차 시작 시각 이후 (YYYY-MM-DD[THH:MM[:SS]], 현지)')
    ap.add_argument('--until', help='회차 시작 시각 이전')
    ap.add_argument('--env', help='real | sim | offline 만')
    ap.add_argument('--expect-commit', help='회차 run_start.params.git_commit 과 대조할 커밋 (앞부분 가능)')
    ap.add_argument('--repo', help='내 저장소 경로: HEAD 커밋·파라미터 파일 sha256 대조')
    ap.add_argument('--window', nargs=2, metavar=('START', 'END'),
                    help='처리량 관측 시간 (현지 벽시계, 예: 2026-12-10T13:00 2026-12-10T15:00). 없으면 첫 시작~마지막 끝')
    ap.add_argument('--planned', help='사전 지정 회차 목록 (기본 <root>/planned_runs.yaml 이 있으면)')
    ap.add_argument('--placement', help='배치 실측 CSV (기본 <root>/placement.csv 가 있으면)')
    ap.add_argument('--config', help='판정 값 yaml (기본 tools/metrics/metrics.yaml)')
    ap.add_argument('--out', help='보고서 파일 (.json 이면 JSON, 그 밖은 Markdown)')
    a = ap.parse_args(argv)
    since = runrec.parse_when(a.since) if a.since else None
    until = runrec.parse_when(a.until) if a.until else None
    if until and len(a.until) <= 10:  # 날짜만 주면 그날 끝까지
        until = until.replace(hour=23, minute=59, second=59)
    window = (runrec.parse_when(a.window[0]), runrec.parse_when(a.window[1])) if a.window else None
    try:
        rep = compute(os.path.expanduser(a.root), a.kind, since, until, a.env, a.expect_commit,
                      os.path.expanduser(a.repo) if a.repo else None, window, a.planned, a.placement, a.config)
    except FileNotFoundError as e:
        print(f'오류: {e}', file=sys.stderr)
        return 2
    md = render_md(rep)
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            if a.out.endswith('.json'):
                json.dump(rep, f, ensure_ascii=False, indent=2, default=str)
            else:
                f.write(md + '\n')
    print(md)
    if rep['runs_total'] == 0 or rep['runs_selected'] == 0:
        print(f"오류: 집계할 회차가 없음 (전체 {rep['runs_total']}, 조건에 맞는 것 {rep['runs_selected']}) — "
              f'뿌리 폴더·--kind·기간을 확인', file=sys.stderr)
        return 3
    return 0


if __name__ == '__main__':
    sys.exit(main())
