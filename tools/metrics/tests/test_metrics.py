"""tools/metrics 검사 (ROS 없이): 합성 회차 폴더로 분모·개입·연습 제외·정정·사이클 타임, bag 대조 순수 로직.

  python3 -m pytest -q tools/metrics/tests
"""
import datetime as dt
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import metrics  # noqa: E402
import replay_check  # noqa: E402
import runrec  # noqa: E402

COMMIT = 'a' * 40


def start(rid, kind='eval', t=100.0, received=None, test_type='full', env='real', wall='2026-12-05T10:00:00+0900',
          commit=COMMIT, dirty='clean'):
    return {'type': 'run_start', 'run_id': rid, 'run_kind': kind, 'test_type': test_type, 'env': env,
            'mission_version': 'v1', 'input_source': 'live_camera', 'start': t, 'wall_start': wall,
            'params': {'files': [{'path': '/x/install/recycle_mission/share/recycle_mission/config/mission.yaml',
                                  'sha256': 'f' * 64}], 'effective_sha256': 'e' * 64, 'git_commit': commit,
                       'git_dirty': dirty},
            'instruction': {'text': '캔 수거해줘', 'received': t if received is None else received, 'start': t}}


def end(rid, outcome, t_start, t_end, kind='eval', ivs=(), stage='', succeeded=None, test_type='full'):
    return {'type': 'run_end', 'run_id': rid, 'run_kind': kind, 'test_type': test_type, 'env': 'real',
            'start': t_start, 'end': t_end, 'duration_s': t_end - t_start, 'outcome': outcome, 'fail_stage': stage,
            'reason': '', 'cycles': 1, 'succeeded': (1 if outcome == 'success' else 0) if succeeded is None else succeeded,
            'failed': 0, 'autonomous': not ivs, 'autonomous_success': outcome == 'success' and not ivs,
            'interventions': list(ivs)}


def cycle(rid, t0, t1, ok=True, attempt=1, fail_stage='Pick/CHECK_GRASP_SUCCESS'):
    return {'type': 'cycle', 'run_id': rid, 'cycle': 1, 'class': 'can', 'attempt': attempt, 'start': t0, 'end': t1,
            'cycle_time_s': t1 - t0, 'result': 'success' if ok else 'fail', 'reason': '',
            'stages': [{'name': 'Drive', 'result': 'ok'}, {'name': fail_stage, 'result': 'ok' if ok else 'fail'}]}


def write_run(root, rid, lines, extra=None):
    d = root / runrec.run_files('', rid, '').strip('/')
    d.mkdir(parents=True, exist_ok=True)
    (d / 'mission.jsonl').write_text(''.join(json.dumps(x, ensure_ascii=False) + '\n' for x in lines))
    for name, rows in (extra or {}).items():
        (d / name).write_text(''.join(json.dumps(x, ensure_ascii=False) + '\n' for x in rows))


IV = {'t': 150.0, 'wall': '2026-12-05T10:00:50+0900', 'kind': 'reposition_object', 'reason': '넘어진 캔 세움',
      'state': 'Drive/FOLLOW_PATH'}


@pytest.fixture
def root(tmp_path):
    # eval 5 회: 자율 성공 · 개입 후 성공 · 실패 · node_shutdown · run_end 없음 / 연습 1 회 / 단위 시험 1 회
    write_run(tmp_path, 'E1', [start('E1', t=100.0, received=98.0), cycle('E1', 105, 160), end('E1', 'success', 100, 160)])
    write_run(tmp_path, 'E2', [start('E2', t=200.0), {'type': 'intervention', 'run_id': 'E2', **IV},
                               cycle('E2', 205, 250), end('E2', 'success', 200, 260, ivs=[IV])])
    write_run(tmp_path, 'E3', [start('E3', t=300.0), cycle('E3', 305, 330, ok=False),
                               end('E3', 'fail', 300, 340, stage='Pick/CHECK_GRASP_SUCCESS')])
    write_run(tmp_path, 'E4', [start('E4', t=400.0), dict(end('E4', 'aborted', 400, 430, stage='Drive/FOLLOW_PATH'),
                                                          reason='node_shutdown')])
    write_run(tmp_path, 'E5', [start('E5', t=500.0), cycle('E5', 505, 525, ok=False)])  # SIGKILL: run_end 없음
    write_run(tmp_path, 'P1', [start('P1', kind='practice', t=600.0), end('P1', 'success', 600, 610, kind='practice')])
    write_run(tmp_path, 'U1', [start('U1', t=700.0, test_type='unit_vlm'),
                               end('U1', 'hold', 700, 705, stage='Search/SELECT_TARGET', test_type='unit_vlm')],
              extra={'vlm_log.jsonl': [{'answer': 'can', 'accepted': True, 'vlm_verdict': 'ambiguous',
                                        'vlm_hold_reason': '캔이 두 개'}]})
    write_run(tmp_path, 'E1', [start('E1', t=100.0, received=98.0), cycle('E1', 105, 160),
                               end('E1', 'success', 100, 160)],
              extra={'vla.jsonl': [{'type': 'window_open', 'run_id': 'v1'},
                                   {'type': 'step', 'verdict': 'accept', 'sent': True},
                                   {'type': 'step', 'verdict': 'reject', 'sent': False},
                                   {'type': 'result', 'outcome': 'reached'}],
                     'vlm_log.jsonl': [{'answer': 'can', 'accepted': True}]})
    return tmp_path


def full(rep, env='real'):
    return rep['by_env'][env]['full']


def test_denominator_counts_every_started_eval_run(root):
    rep = metrics.compute(str(root))
    m = full(rep)
    assert m['started'] == 5  # E1~E5, 연습·단위 빠짐
    assert m['autonomous_success'] == 1 and m['autonomous_success_rate'] == pytest.approx(0.2)
    assert m['outcomes'] == {'success': 2, 'fail': 1, 'aborted': 2}
    assert m['missing_run_end'] == ['E5']
    assert rep['excluded'] == {'run_kind=practice': 1}
    assert rep['by_env']['real']['unit'] == {'unit_vlm': {'hold': 1}}


def test_missing_run_end_is_aborted_with_lower_bound_time():
    runs = runrec.build_runs([start('X', t=10.0), cycle('X', 12, 40, ok=False)])
    r = runs[0]
    assert r['outcome'] == 'aborted' and r['missing_end'] and not r['autonomous_success']
    assert r['cycle_time_s'] == pytest.approx(30.0) and r['cycle_time_estimated']


def test_intervention_makes_success_non_autonomous(root):
    m = full(metrics.compute(str(root)))
    assert m['success_with_intervention'] == 1
    assert m['runs_with_intervention'] == 1 and m['interventions_total'] == 1  # 줄과 run_end 목록 중복 제거
    assert m['intervention_kinds'] == {'reposition_object': 1}


def test_intervention_line_counts_even_if_run_end_list_is_empty():
    warn = []
    runs = runrec.build_runs([start('X'), {'type': 'intervention', 'run_id': 'X', **IV},
                              end('X', 'success', 100, 150)], warn)
    assert not runs[0]['autonomous_success'] and len(runs[0]['interventions']) == 1
    assert any('개입 줄' in w for w in warn)


def test_orphan_intervention_not_attached_to_run(tmp_path):
    write_run(tmp_path, 'A', [start('A'), end('A', 'success', 100, 150)])
    (tmp_path / 'no_run').mkdir()
    (tmp_path / 'no_run' / 'interventions.jsonl').write_text(json.dumps(
        {'type': 'intervention', 'run_id': 'none', 'previous_run_id': 'A', **IV}) + '\n')
    assert full(metrics.compute(str(tmp_path)))['autonomous_success'] == 1


def test_practice_excluded_by_default_and_report_says_so(root):
    rep = metrics.compute(str(root))
    md = metrics.render_md(rep)
    assert 'P1' not in md and '연습(practice) 회차는 기본으로 뺐다' in md
    rep_all = metrics.compute(str(root), kind='all')
    assert full(rep_all)['started'] == 6 and '평가 지표로 제출하지 말 것' in metrics.render_md(rep_all)


def test_cycle_time_uses_instruction_received_and_throughput(root):
    m = full(metrics.compute(str(root)))
    # E1 62 (98→160) · E2 60 · E3 40 · E4 30 · E5 25 (하한: 마지막 cycle end)
    assert m['cycle_time_s']['sum'] == pytest.approx(62 + 60 + 40 + 30 + 25)
    assert m['cycle_time_lower_bound'] == ['E5']
    assert m['throughput_per_hour'] == pytest.approx(1 / (217 / 3600.0))
    assert m['items_autonomous'] == 1


def test_cycle_time_edge_cases():
    warn = []
    runs = runrec.build_runs([
        start('neg', t=100.0), end('neg', 'fail', 100, 90),                     # 끝이 시작보다 앞 → 측정 불가
        start('zero', t=50.0, received=0.0), end('zero', 'hold', 50, 50),       # received 0 → start 사용, 0 s
        {'type': 'run_start', 'run_id': 'nostart', 'instruction': {}},          # 시각 없음
    ], warn)
    by = {r['run_id']: r for r in runs}
    assert by['neg']['cycle_time_s'] is None and any('음수' in w for w in warn)
    assert by['zero']['cycle_time_s'] == 0.0 and by['zero']['t0_source'] == 'run_start.start'
    assert by['nostart']['cycle_time_s'] is None and by['nostart']['outcome'] == 'aborted'
    m = metrics.full_process_metrics(runs)
    assert m['cycle_time_unknown'] == ['neg', 'nostart'] and m['throughput_per_hour'] is None  # 합 0 s


def test_duplicate_lines_and_end_without_start():
    warn = []
    runs = runrec.build_runs([start('A'), start('A'), end('A', 'fail', 100, 110), end('A', 'success', 100, 120),
                              end('B', 'success', 0, 1)], warn)
    assert len(runs) == 1 and runs[0]['outcome'] == 'fail'
    assert any('run_end 만 있고' in w for w in warn)


def test_relabel_applied_without_touching_originals(root):
    orig = (root / 'E3' / 'mission.jsonl').read_text()
    (root / 'relabel.jsonl').write_text('\n'.join(json.dumps(x, ensure_ascii=False) for x in [
        {'run_id': 'E3', 'field': 'run_kind', 'from': 'eval', 'to': 'practice', 'reason': ':연습 잊음', 'by': 'A'},
        {'run_id': 'P1', 'field': 'run_kind', 'from': 'practice', 'to': 'eval', 'reason': '잘 돼서', 'by': 'B'},
        {'run_id': 'E4', 'field': 'outcome', 'from': 'aborted', 'to': 'success', 'reason': 'x', 'by': 'C'},
        {'run_id': 'E5', 'field': 'run_kind', 'from': 'eval', 'to': 'practice', 'by': 'D'},  # 사유 없음
        {'run_id': 'E2', 'field': 'run_kind', 'from': 'practice', 'to': 'practice', 'reason': 'r'},  # from 불일치
    ]) + '\n')
    rep = metrics.compute(str(root))
    assert [r['run_id'] for r in rep['relabels_applied']] == ['E3']
    rej = {r['run_id']: r['rejected_reason'] for r in rep['relabels_rejected']}
    assert set(rej) == {'P1', 'E4', 'E5', 'E2'}
    assert '연습 → 평가' in rej['P1'] and '정정할 수 없는 필드' in rej['E4'] and '사유' in rej['E5']
    assert full(rep)['started'] == 4  # E3 는 연습으로 빠짐, P1 은 그대로 연습
    md = metrics.render_md(rep)
    assert '정정 (relabel.jsonl' in md and '**거부**' in md and ':연습 잊음' in md
    assert (root / 'E3' / 'mission.jsonl').read_text() == orig


def test_relabel_void_drops_run_but_lists_it(root):
    (root / 'relabel.jsonl').write_text(json.dumps(
        {'run_id': 'E4', 'field': 'void', 'from': False, 'to': True, 'reason': '물품 규격 아님'}) + '\n')
    rep = metrics.compute(str(root))
    assert full(rep)['started'] == 4 and rep['excluded']['무효 처리 (relabel)'] == 1


def test_since_until_filter(root, tmp_path):
    write_run(root, 'late', [start('late', wall='2026-12-07T09:00:00+0900'), end('late', 'success', 100, 110)])
    rep = metrics.compute(str(root), since=runrec.parse_when('2026-12-06'))
    assert full(rep)['started'] == 1
    rep = metrics.compute(str(root), until=dt.datetime(2026, 12, 5, 23, 59, 59))
    assert full(rep)['started'] == 5


def test_env_groups_not_summed(root):
    write_run(root, 'S1', [dict(start('S1'), env='sim', input_source='sim_camera'), end('S1', 'success', 100, 120)])
    rep = metrics.compute(str(root))
    assert full(rep, 'sim')['started'] == 1 and full(rep, 'real')['started'] == 5


def test_vlm_vla_counts(root):
    rep = metrics.compute(str(root))
    g = rep['by_env']['real']
    assert g['vlm']['verdicts'] == {'ambiguous': 1} and g['vlm']['hold'] == 1 and g['vlm']['answers'] == {'can': 2}
    assert g['vla']['windows'] == 1 and g['vla']['steps'] == {'accept': 1, 'reject': 1} and g['vla']['sent'] == 1
    assert g['vla']['results'] == {'reached': 1}


def test_fail_stage_breakdown(root):
    m = full(metrics.compute(str(root)))
    assert m['fail_stages'] == {'fail @ Pick/CHECK_GRASP_SUCCESS': 1, 'aborted @ Drive/FOLLOW_PATH': 1, 'aborted @ -': 1,
                               'success(개입) @ -': 1}
    assert m['cycles']['fail_at_stage'] == {'Pick/CHECK_GRASP_SUCCESS': 2}


def test_param_fingerprint(root, tmp_path):
    rep = metrics.compute(str(root), expect_commit='aaaaaaa')
    assert not [p for p in rep['params']['problems'] if '≠' in p]
    rep = metrics.compute(str(root), expect_commit='bbbbbbb')
    assert sum('≠ 기대' in p for p in rep['params']['problems']) == 6  # 단위 시험 eval 포함
    write_run(root, 'D', [start('D', dirty='dirty', commit='unknown'), end('D', 'fail', 100, 110)])
    probs = metrics.compute(str(root))['params']['problems']
    assert any('D: git_dirty=dirty' in p for p in probs) and any('D: git_commit unknown' in p for p in probs)


def test_param_file_sha_against_repo(root, tmp_path):
    repo = tmp_path / 'repo'
    pkg = repo / 'ros2' / 'mission' / 'recycle_mission'  # 묶음 폴더 (ros2/<묶음>/<pkg>)
    cfg = pkg / 'config'
    cfg.mkdir(parents=True)
    (pkg / 'package.xml').write_text('<package/>\n')
    (cfg / 'mission.yaml').write_text('x: 1\n')
    assert metrics.repo_path_for('/x/install/recycle_mission/share/recycle_mission/config/mission.yaml',
                                 str(repo)) == str(cfg / 'mission.yaml')
    # 옛 회차 기록의 평평한 소스 경로 (/ros2/<pkg>/...) 와 새 묶음 경로 둘 다 같은 파일로
    assert metrics.repo_path_for('/home/u/ws/src/repo/ros2/' + 'recycle_mission/config/mission.yaml',
                                 str(repo)) == str(cfg / 'mission.yaml')
    assert metrics.repo_path_for('/home/u/ws/src/repo/ros2/mission/recycle_mission/config/mission.yaml',
                                 str(repo)) == str(cfg / 'mission.yaml')
    assert metrics.repo_path_for('/x/install/recycle_none/share/recycle_none/config/mission.yaml', str(repo)) is None
    rep = metrics.compute(str(root), expect_commit=COMMIT, repo=str(repo))
    assert any('sha256 이 기록과 다름' in p for p in rep['params']['problems'])  # 기록은 'f'*64


def test_cli_writes_md_and_json(root, tmp_path, capsys):
    assert metrics.main([str(root), '--out', str(tmp_path / 'r.json')]) == 0
    data = json.loads((tmp_path / 'r.json').read_text())
    assert data['by_env']['real']['full']['started'] == 5
    assert metrics.main([str(root), '--out', str(tmp_path / 'r.md'), '--until', '2026-12-05']) == 0
    assert '자율 성공률' in (tmp_path / 'r.md').read_text()


def test_broken_json_line_is_skipped_with_warning(tmp_path):
    write_run(tmp_path, 'A', [start('A'), end('A', 'success', 100, 150)])
    with open(tmp_path / 'A' / 'mission.jsonl', 'a') as f:
        f.write('{"type": "cyc')  # 전원 차단으로 잘린 줄
    rep = metrics.compute(str(tmp_path))
    assert full(rep)['started'] == 1 and any('JSON 아님' in w for w in rep['warnings'])


# ---------------- replay_check: 순수 대조 로직 ----------------

def status(rid, t, active, outcome='', iv=0, state='NAV'):
    return {'header': {'stamp': {'sec': int(t), 'nanosec': int(round((t - int(t)) * 1e9))}}, 'run_id': rid,
            'run_active': active, 'run_outcome': outcome, 'interventions': iv, 'state': state}


def runlog(lines):
    return [{'data': json.dumps(x, ensure_ascii=False)} for x in lines]


def ev(t, channel, verdict):
    return {'header': {'stamp': {'sec': int(t), 'nanosec': 0}}, 'channel': channel, 'verdict': verdict}


def folder_and_bag():
    lines = [start('A', t=100.0, received=99.0), cycle('A', 101, 150), end('A', 'success', 100, 160),
             start('H', t=200.0), end('H', 'hold', 200, 205, stage='Search/SELECT_TARGET')]
    folder = runrec.build_runs(lines)
    return lines, folder


def test_replay_all_match():
    lines, folder = folder_and_bag()
    warn = []
    bag = replay_check.runs_from_run_log(runlog(lines), warn)
    st = replay_check.runs_from_status([status('A', 100.2, True), status('A', 160.3, False, 'success'),
                                        status('H', 200.1, True), status('H', 205.0, False, 'hold')])
    rows = replay_check.compare(folder, bag, st, [ev(120, 'arm', 'accept'), ev(202, 'base', 'reject')])
    s = replay_check.summarize_rows(rows)
    assert s['mismatch'] == 0 and s['compared'] > 8 and not warn
    hold = [r for r in rows if r['run_id'] == 'H' and r['item'].startswith('보류')]
    assert hold and hold[0]['match'] is True


def test_replay_detects_outcome_and_time_mismatch():
    lines, folder = folder_and_bag()
    bag_lines = [dict(x) for x in lines]
    bag_lines[2] = end('A', 'fail', 100, 170, stage='Place/CONFIRM_IN_BIN')   # bag 에는 다른 결과·시각
    bag = replay_check.runs_from_run_log(runlog(bag_lines), [])
    st = replay_check.runs_from_status([status('A', 100.0, True), status('A', 175.0, False, 'fail', iv=1)])
    rows = replay_check.compare(folder, bag, st, [])
    bad = {(r['item'], r['source']) for r in rows if r['match'] is False}
    assert ('결과', 'run_log') in bad and ('사이클 타임 [s]', 'run_log') in bad
    assert ('결과', 'status') in bad and ('회차 시간 [s] (start→end)', 'status') in bad and ('개입 수', 'status') in bad


def test_replay_hold_with_motion_is_mismatch():
    lines, folder = folder_and_bag()
    bag = replay_check.runs_from_run_log(runlog(lines), [])
    # 보류(205 s) 전 수락은 정상 (관측 자세 이동), 보류 뒤 수락만 불일치
    rows = replay_check.compare(folder, bag, {}, [ev(203, 'arm', 'accept'), ev(207, 'base', 'accept')])
    hold = [r for r in rows if r['run_id'] == 'H' and r['item'].startswith('보류')][0]
    assert hold['match'] is False and hold['bag'] == 'Gate accept 1'
    rows = replay_check.compare(folder, bag, {}, [ev(203, 'arm', 'accept')])
    assert [r for r in rows if r['run_id'] == 'H' and r['item'].startswith('보류')][0]['match'] is True


def test_replay_presence():
    _, folder = folder_and_bag()
    extra = runrec.build_runs([start('Z', t=900.0), end('Z', 'fail', 900, 910)])
    rows = replay_check.compare(folder[:1], extra, {}, [])
    pres = {r['run_id']: r['match'] for r in rows if r['item'] == '회차 존재'}
    assert pres == {'A': None, 'Z': False}  # 폴더에만 = 비교 불가, bag 에만 = 불일치


def test_status_without_end_and_mid_run_start():
    st = replay_check.runs_from_status([status('A', 10, False, 'success')])  # bag 이 회차 도중에 시작됨
    assert st['A']['start'] is None and st['A']['end'] == 10 and st['A']['outcome'] == 'success'
    st = replay_check.runs_from_status([status('B', 1, True), status('B', 2, True, state='PICK')])
    assert st['B']['end'] is None and st['B']['states'] == ['NAV', 'PICK']
    # 미션 3계층: RUN 중에는 Task 이름, 같은 Task 안 Action 변화는 한 번만, 끝나면 상위 상태
    msgs = [dict(status('C', 1, True, state='RUN'), task='Search', action='DETECT_ITEMS'),
            dict(status('C', 2, True, state='RUN'), task='Search', action='SELECT_TARGET'),
            dict(status('C', 3, True, state='RUN'), task='Drive', action='SET_DRIVE_GOAL', drive_target='OBJECT'),
            dict(status('C', 4, False, 'hold', state='COMPLETE'), task='', action='')]
    assert replay_check.runs_from_status(msgs)['C']['states'] == ['Search', 'Drive', 'COMPLETE']
    assert replay_check.stamp_s({}) is None


def test_replay_render_and_cli_without_rosbag(tmp_path, capsys, monkeypatch):
    lines, folder = folder_and_bag()
    rows = replay_check.compare(folder, replay_check.runs_from_run_log(runlog(lines), []), {}, [])
    md = replay_check.render_md(rows, 'bag', 'root', {'storage': 'mcap'}, [])
    assert '불일치 0' in md and '| A | 결과 |' in md

    def no_bag(*_a, **_k):
        raise ImportError('No module named rosbag2_py')
    monkeypatch.setattr(replay_check, 'read_bag', no_bag)
    assert replay_check.main([str(tmp_path), str(tmp_path)]) == 2
    assert '건너뜀' in capsys.readouterr().err


# ---------------- 계획 회차 · 배치 실측 · 관측 시간 처리량 ----------------

def test_planned_runs_missing_record_counts_as_aborted(root):
    (root / 'planned_runs.yaml').write_text(
        'planned:\n'
        '  - {slot: FULL-01, run_id: E1}\n'
        '  - {slot: FULL-02, run_id: E2}\n'
        '  - {slot: FULL-03, run_id: ""}\n'          # 시작했는데 기록 없음
        '  - {slot: FULL-04, run_id: GONE}\n')       # 적은 ID 의 폴더가 없음
    rep = metrics.compute(str(root))
    m = full(rep)
    assert m['started'] == 7  # E1~E5 + 계획 2 (계획에 없는 E3~E5 도 빼지 않음)
    assert sorted(m['planned_missing_record']) == ['GONE', 'planned:FULL-03']
    assert m['outcomes']['aborted'] == 4
    assert any('계획에 없는 eval 전체 공정 회차 E3' in w for w in rep['warnings'])
    assert any('FULL-03' in w and 'missing_record' in w for w in rep['warnings'])
    assert '계획했는데 기록 없음' in metrics.render_md(rep)


def placement_csv(root, rows):
    lines = ['run_id,target,measured_x_mm,measured_y_mm,error_mm,measured_by,photo']
    lines += [f'{r},bin_can_center,3,4,{e},B,photos/{r}.jpg' for r, e in rows]
    (root / 'placement.csv').write_text('\n'.join(lines) + '\n')


def test_placement_over_tolerance_turns_success_into_fail(root, tmp_path):
    placement_csv(root, [('E1', 25.0), ('E2', 5.0)])
    cfg = tmp_path / 'm.yaml'
    cfg.write_text('placement_tolerance_mm: 20\n')
    rep = metrics.compute(str(root), config=str(cfg))
    m = full(rep)
    assert m['autonomous_success'] == 0 and m['outcomes']['fail'] == 2
    assert m['fail_stages']['fail @ PLACEMENT'] == 1
    assert m['placement']['status'] == {'over_tolerance': ['E1'], 'ok': ['E2']}
    assert m['placement']['error_mm']['n'] == 1  # 성공으로 남은 E2(개입 후 성공) 만 통계에, fail 로 바뀐 E1 은 빠짐


def test_placement_stats_and_unconfirmed(root, tmp_path):
    placement_csv(root, [('E2', 5.0)])
    cfg = tmp_path / 'm.yaml'
    cfg.write_text('placement_tolerance_mm: 20\n')
    m = full(metrics.compute(str(root), config=str(cfg)))
    assert m['placement']['status'] == {'unconfirmed_placement': ['E1'], 'ok': ['E2']}
    assert m['placement']['error_mm']['mean'] == 5.0
    assert m['autonomous_success'] == 1  # 실측 없음은 표시만 (판정은 바꾸지 않음)


def test_placement_tolerance_tbd(root):
    placement_csv(root, [('E1', 999.0)])
    rep = metrics.compute(str(root))  # 기본 metrics.yaml: placement_tolerance_mm null
    m = full(rep)
    assert m['autonomous_success'] == 1 and m['placement']['status']['tolerance_tbd'] == ['E1']
    assert '허용 TBD' in metrics.render_md(rep)


def test_placement_csv_bad_rows(tmp_path):
    p = tmp_path / 'p.csv'
    p.write_text('run_id,error_mm\nA,1\n')
    with pytest.raises(ValueError):
        runrec.load_placement(str(p), [])
    placement_csv(tmp_path, [('A', 'x'), ('B', 3)])
    warn = []
    rows = runrec.load_placement(str(tmp_path / 'placement.csv'), warn)
    assert list(rows) == ['B'] and any('숫자가 아님' in w for w in warn)


def test_throughput_window(root):
    # 시각: 모든 회차 wall_start 10:00:00 (fixture). E1 끝 = 시작 + 62 s
    m = full(metrics.compute(str(root), window=(dt.datetime(2026, 12, 5, 10, 0), dt.datetime(2026, 12, 5, 11, 0))))
    tw = m['throughput_window']
    assert tw['source'] == 'given' and tw['completed'] == 1 and tw['per_hour'] == pytest.approx(1.0)
    m = full(metrics.compute(str(root), window=(dt.datetime(2026, 12, 5, 9, 0), dt.datetime(2026, 12, 5, 10, 0, 30))))
    assert m['throughput_window']['completed'] == 0  # E1 은 10:01:02 에 끝남 → 창 밖
    m = full(metrics.compute(str(root)))
    tw = m['throughput_window']
    assert tw['source'] == 'first_start_to_last_end' and tw['completed'] == 1
    assert tw['hours'] == pytest.approx(62 / 3600.0)  # 10:00:00 → 가장 늦은 끝 (E1 62 s)
    md = metrics.render_md(metrics.compute(str(root)))
    assert '처리량 (관측 시간)' in md and '첫 회차 시작~마지막 회차 끝' in md and '처리량 (사이클 합, 참고)' in md


# ---------------- replay_check: 보류 뒤 원 토픽 · VLA 결과 · 방식 열 ----------------

HOLD_CFG = runrec.load_config()['hold_check']
HOLD_TOPICS = {'/cmd_vel', '/joint_states', '/navigate_to_pose/_action/status', '/navigate_to_pose/_action/feedback',
               '/arm_task/_action/status', '/arm_task/_action/feedback', '/arm_controller/joint_trajectory',
               '/gripper_controller/joint_trajectory'}


def js(t, q1):
    return {'header': {'stamp': {'sec': int(t), 'nanosec': 0}}, 'name': ['joint1', 'gripper_left_joint'],
            'position': [q1, 0.015]}


def tw(t, vx):
    return {'header': {'stamp': {'sec': int(t), 'nanosec': 0}}, 'twist': {'linear': {'x': vx}, 'angular': {'z': 0.0}}}


def hold_run():
    return runrec.build_runs([start('H', t=200.0), end('H', 'hold', 200, 205, stage='Search/SELECT_TARGET')])[0]


def test_hold_block_clean():
    topics = {'/cmd_vel': [tw(203, 0.1), tw(206, 0.0)],          # 보류 전 이동은 허용
              '/joint_states': [js(201, 0.0), js(204, 0.5), js(206, 0.5), js(209, 0.505)]}
    rows = replay_check.hold_block_rows(hold_run(), topics, HOLD_CFG, HOLD_TOPICS)
    assert all(r['match'] is True for r in rows) and all(r['method'] == '재계산' for r in rows)


def test_hold_block_detects_motion_nav_and_arm():
    topics = {'/cmd_vel': [tw(206, 0.05)],
              '/joint_states': [js(206, 0.0), js(208, 0.1)],
              '/navigate_to_pose/_action/status': [{'status_list': [
                  {'status': 2, 'goal_info': {'goal_id': {'uuid': [1]}, 'stamp': {'sec': 207, 'nanosec': 0}}}]}],
              '/arm_controller/joint_trajectory': [{'header': {'stamp': {'sec': 207, 'nanosec': 0}}}]}
    rows = replay_check.hold_block_rows(hold_run(), topics, HOLD_CFG, HOLD_TOPICS)
    bad = {r['item'] for r in rows if r['match'] is False}
    assert bad == {'0 아닌 /cmd_vel', 'navigate_to_pose 목표 수락', 'arm_controller 명령', '관절 움직임'}


def test_hold_block_missing_topics_not_counted():
    rows = replay_check.hold_block_rows(hold_run(), {}, HOLD_CFG, set())
    assert all(r['match'] is None and r['note'] == '확인 불가' for r in rows)
    no_end = runrec.build_runs([start('X')])[0]
    no_end['end'] = None
    assert replay_check.hold_block_rows(no_end, {}, HOLD_CFG, HOLD_TOPICS)[0]['match'] is None


def test_vla_rows_from_recompute_json():
    res = {'counts': {'match': 3, 'partial': 2, 'skipped': 1, 'mismatch': 1},
           'steps': [{'seq': 7, 'run_id': 'w1', 'status': 'mismatch', 'logged_verdict': 'accept',
                      'recomputed_verdict': 'reject', 'diffs': ["verdict: 기록 'accept' ≠ 재계산 'reject'"]}]}
    rows = replay_check.vla_rows('A', res, '폴더 vla.jsonl')
    assert rows[0]['match'] is False and rows[0]['method'] == '부분 재계산' and 'partial 2' in rows[0]['note']
    assert rows[1]['item'] == 'VLA seq 7 (w1)' and 'verdict' in rows[1]['note']
    assert replay_check.vla_rows('A', {'counts': {'skipped': 2}}, '')[0]['match'] is None


def test_vla_inputs_prefers_bag_steps(tmp_path):
    d = tmp_path / 'A'
    d.mkdir()
    lines = [{'type': 'window_open', 'run_id': 'w1'}, {'type': 'step', 'run_id': 'w1', 'seq': 1, 'src': 'folder'}]
    (d / 'vla.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in lines))
    got, src, _ = replay_check.vla_inputs(str(d), [])
    assert src == '폴더 vla.jsonl (폴더 window_open)' and got[1]['src'] == 'folder'
    bag = [{'data': json.dumps({'type': 'step', 'run_id': 'w1', 'seq': 1, 'src': 'bag'})},
           {'data': json.dumps({'type': 'step', 'run_id': 'other', 'seq': 9})}]
    got, src, _ = replay_check.vla_inputs(str(d), bag)
    assert src.startswith('bag') and [x.get('src') for x in got] == [None, 'bag']


def test_vla_inputs_uses_bag_window_open(tmp_path):
    """새 어댑터는 window_open 도 /vla/decision 에 낸다 → bag 창 정보 우선, 회차 폴더 없이도, 회차는 mission_run_id."""
    w = {'type': 'window_open', 'run_id': 'w1', 'mission_run_id': 'A', 'src': 'bag'}
    bag = [{'data': json.dumps(w)}, {'data': json.dumps({'type': 'step', 'run_id': 'w1', 'seq': 1})},
           {'data': json.dumps({'type': 'window_open', 'run_id': 'w9', 'mission_run_id': 'B'})}, {'data': 'x'}]
    got, src, warn = replay_check.vla_inputs(None, bag, 'A')
    assert src == 'bag /vla/decision (bag window_open)' and [x['run_id'] for x in got] == ['w1', 'w1'] and not warn
    d = tmp_path / 'A'
    d.mkdir()
    (d / 'vla.jsonl').write_text(json.dumps({'type': 'window_open', 'run_id': 'w2', 'src': 'folder'}) + '\n')
    got, src, warn = replay_check.vla_inputs(str(d), bag)
    assert got[0]['src'] == 'bag' and warn and '다름' in warn[0]
    wins, steps = replay_check.bag_vla_lines(bag)
    assert set(wins) == {'A', 'B'} and len(steps) == 1


def test_check_without_vla_binary_warns(tmp_path):
    write_run(tmp_path, 'A', [start('A'), end('A', 'success', 100, 150)],
              extra={'vla.jsonl': [{'type': 'window_open', 'run_id': 'w1'}]})
    rows, warn = replay_check.check({}, {'present': []}, str(tmp_path), runrec.load_config(), exe='')
    assert any('vla_recompute 실행 파일 없음' in w for w in warn)
    md = replay_check.render_md(rows, 'b', str(tmp_path), {}, warn, by='홍')
    assert '| 방식 |' in md and '| 재현자 |' in md and '재현자: 홍' in md


# ---------------- 시험 리뷰 지적 ----------------

def test_hold_window_ends_at_next_run_start():
    runs = runrec.build_runs([start('H', t=200.0), end('H', 'hold', 200, 205, stage='Search/SELECT_TARGET'),
                              start('N', t=207.0), end('N', 'success', 207, 260)])
    assert replay_check.hold_window(runs[0], runs, 5.0) == (205.0, 207.0)   # 다음 회차 시작이 먼저
    assert replay_check.hold_window(runs[0], runs[:1], 5.0) == (205.0, 210.0)
    # 다음 회차(N)의 이동은 보류 회차 탓이 아니다
    topics = {'/cmd_vel': [tw(203, 0.2), tw(208, 0.2)]}
    rows = replay_check.hold_block_rows(runs[0], topics, HOLD_CFG, {'/cmd_vel'}, runs)
    assert [r['match'] for r in rows if r['item'] == '0 아닌 /cmd_vel'] == [True]
    rows = replay_check.hold_block_rows(runs[0], {'/cmd_vel': [tw(206, 0.2)]}, HOLD_CFG, {'/cmd_vel'}, runs)
    assert [r['match'] for r in rows if r['item'] == '0 아닌 /cmd_vel'] == [False]


def test_void_relabel_accepts_only_json_bool(root):
    (root / 'relabel.jsonl').write_text('\n'.join(json.dumps(x) for x in [
        {'run_id': 'E3', 'field': 'void', 'to': 'false', 'reason': 'r'},
        {'run_id': 'E4', 'field': 'void', 'to': 1, 'reason': 'r'},
        {'run_id': 'E5', 'field': 'void', 'from': 'no', 'to': True, 'reason': 'r'},
        {'run_id': 'E2', 'field': 'void', 'from': False, 'to': False, 'reason': '확인만'},
    ]) + '\n')
    rep = metrics.compute(str(root))
    rej = {r['run_id']: r['rejected_reason'] for r in rep['relabels_rejected']}
    assert set(rej) == {'E3', 'E4', 'E5'} and all('JSON true/false' in v for v in rej.values())
    assert [r['run_id'] for r in rep['relabels_applied']] == ['E2'] and full(rep)['started'] == 5


def test_test_type_relabel_validated(root):
    (root / 'relabel.jsonl').write_text('\n'.join(json.dumps(x) for x in [
        {'run_id': 'E3', 'field': 'test_type', 'from': 'full', 'to': 'unit', 'reason': 'r'},
        {'run_id': 'E4', 'field': 'test_type', 'from': 'full', 'to': 'Unit_VLM', 'reason': 'r'},
        {'run_id': 'E5', 'field': 'test_type', 'from': 'full', 'to': 'unit_vlm', 'reason': '단위 시험이었음'},
    ]) + '\n')
    rep = metrics.compute(str(root))
    assert {r['run_id'] for r in rep['relabels_rejected']} == {'E3', 'E4'}
    assert [r['run_id'] for r in rep['denominator_relabels']] == ['E5']


def test_denominator_shrink_warns_and_shows_both_rates(root):
    (root / 'relabel.jsonl').write_text('\n'.join(json.dumps(x, ensure_ascii=False) for x in [
        {'run_id': 'E3', 'field': 'run_kind', 'from': 'eval', 'to': 'practice', 'reason': ':연습 잊음', 'by': 'A'},
        {'run_id': 'E4', 'field': 'void', 'from': False, 'to': True, 'reason': '물품 규격 아님', 'by': 'B'},
    ]) + '\n')
    rep = metrics.compute(str(root))
    g = rep['by_env']['real']
    assert g['full']['started'] == 3 and g['raw_rate'] == {'autonomous_success': 1, 'started': 5, 'rate': 0.2}
    assert [r['run_id'] for r in rep['denominator_relabels']] == ['E3', 'E4']
    md = metrics.render_md(rep)
    head = md.split('## ')[0]
    assert '경고: 정정(relabel)으로 eval 전체 공정 분모에서 빠진 회차' in head
    assert 'E3' in head and '**fail (자율 성공 아님)**' in head
    assert '1/3 = 33 %** (정정 반영) · 정정 전 1/5 = 20 %' in md
    # 정정이 없어도 두 값을 항상 적는다
    md = metrics.render_md(metrics.compute(str(tmp_root_copy(root))))
    assert '정정 전 1/5 = 20 %' in md and '경고: 정정' not in md


def tmp_root_copy(root):
    import shutil
    dst = root.parent / (root.name + '_copy')
    shutil.copytree(root, dst, ignore=shutil.ignore_patterns('relabel.jsonl'))
    return dst


def test_cycle_t0_prefers_say_log(root):
    # E1: run_start wall 10:00:00, start 100 s. 지시 입력은 그 4 s 전 (say.py t_input)
    w0 = runrec.wall_epoch('2026-12-05T10:00:00+0900')
    (root / 'E1' / 'say_log.jsonl').write_text('\n'.join(json.dumps(x) for x in [
        {'run_id': 'E1', 'decision': 'reask (불명확)', 't_input': w0 - 30},   # 시작시키지 않은 지시는 무시
        {'run_id': 'E1', 'decision': 'sent', 't_input': w0 - 4.0, 't': w0 + 1},
    ]) + '\n')
    (root / 'E2' / 'say_log.jsonl').write_text(json.dumps({'run_id': 'E2', 'decision': 'sent', 't': w0}) + '\n')
    rep = metrics.compute(str(root))
    rows = {r['run_id']: r for r in rep['by_env']['real']['runs']}
    assert rows['E1']['t0_source'] == 'say_log.t_input' and rows['E1']['cycle_time_s'] == pytest.approx(64.0)
    assert rows['E2']['t0_source'] == 'instruction.received'        # t_input 없는 예전 기록 → 쓰지 않음
    assert rows['E3']['t0_source'] == 'instruction.received'
    assert 'say_log.t_input 1' in metrics.render_md(rep)


def test_cycle_t0_collect_received_label(root):
    rows = {r['run_id']: r for r in metrics.compute(str(root))['by_env']['real']['runs']}
    assert rows['E1']['t0_source'] == 'instruction.received'


def test_root_missing_and_no_runs(tmp_path, capsys):
    assert metrics.main([str(tmp_path / 'nope')]) == 2
    assert '뿌리 폴더가 없음' in capsys.readouterr().err
    assert metrics.main([str(tmp_path)]) == 3
    assert '집계할 회차가 없음' in capsys.readouterr().err


def test_non_numeric_attempt_skipped_with_warning(tmp_path):
    write_run(tmp_path, 'A', [start('A'), dict(cycle('A', 101, 120), attempt='two'), end('A', 'success', 100, 130)])
    rep = metrics.compute(str(tmp_path))
    assert full(rep)['cycles']['retry_attempts'] == 0
    assert any("attempt 가 숫자가 아님 ('two')" in w for w in rep['warnings'])


def test_same_run_in_new_and_old_layout_not_double_counted(tmp_path):
    lines = [start('A'), cycle('A', 101, 120, ok=False), cycle('A', 121, 140), end('A', 'success', 100, 150)]
    write_run(tmp_path, 'A', lines)
    (tmp_path / 'mission_A.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in lines))
    (tmp_path / 'mission_old.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in [
        start('OLD', t=10.0), cycle('OLD', 11, 20), end('OLD', 'success', 10, 30)]))
    rep = metrics.compute(str(tmp_path))
    m = full(rep)
    assert m['started'] == 2 and m['cycles']['total'] == 3   # A 2 + OLD 1 (A 의 예전 사본은 버림)
    assert any('새 형식' in w and 'A' in w for w in rep['warnings'])
