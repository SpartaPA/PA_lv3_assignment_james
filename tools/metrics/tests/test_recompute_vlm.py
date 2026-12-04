"""recompute_vlm.py: mission run_log vlm_select 기록을 같은 판단 코드로 다시 계산·대조.

vlm_recompute (recycle_mission 빌드) 가 필요한 시험은 실행 파일이 없으면 건너뛴다 (노트북). 컨테이너:
  source /opt/ros/lyrical/setup.bash && source ~/lv3_ws/install/setup.bash
  python3 -m pytest -q tools/metrics/tests/test_recompute_vlm.py
"""
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import recompute_vlm  # noqa: E402

# mission.yaml 과 같은 [임시값] 경기장 (4.434 × 6.334 m)
POLY = [0.0, 0.0, 4.434, 0.0, 4.434, 6.334, 0.0, 6.334]


def cand(i, cls, x, y, edge, z=0.07, reason=None):
    c = {'id': i, 'class': cls, 'score': 0.9, 'n': 5, 'edge_dist_m': edge, 'x': x, 'y': y, 'z': z,
         'box': [10, 10, 50, 80]}
    if reason:
        c['reason'] = reason
    return c


def rec(raw, kept, dropped=(), requested=('can',), verdict=None, vlm_id=-1, final='hold', sel=-1, hold='',
        conflict='', marked=None, robot=(2.0, 3.0), first=True, legacy=False, **kw):
    """C++ to_json 과 같은 필드의 vlm_select 기록 (mission 이 남기는 값)."""
    d = {'type': 'vlm_select', 'run_id': '20261205-VLMN-001', 'test_type': 'unit_vlm_normal', 't': 310.5,
         'capture_stamp': 310.0, 'frame': 'map', 'instruction': '캔 수거해줘', 'requested': list(requested),
         'candidates_in': len(kept) + len(dropped), 'candidates_kept': len(kept), 'candidates': list(kept),
         'dropped': list(dropped), 'no_depth_frames': {}, 'no_depth_hold_frames': 3,
         'arena': {'enabled': True, 'polygon': POLY, 'margin_m': 0.05, 'conflict_band_m': 0.15, 'floor_check': False,
                   'min_z_m': -0.05, 'max_z_m': 0.2, 'polygon_sha256': recompute_vlm.polygon_sha256(POLY),
                   'robot_in_arena': True, 'robot_xy': list(robot), 'robot_edge_dist_m': 2.0},
         'detector_count_verdict': 'select', 'vlm_verdict': verdict, 'vlm_id': vlm_id, 'vlm_reason': '',
         'raw_output': raw, 'model': 'qwen3-vl', 'model_digest': None, 'prompt_sha256': 'p' * 64,
         'image_sha256': 'i' * 64, 'request_options': '{}', 'latency_s': 3.2,
         'marked_ids': [c['id'] for c in kept] if marked is None else marked, 'not_in_view_ids': [],
         'image_path': '', 'final_action': final, 'selected_id': sel, 'hold_reason': hold, 'detail': '',
         'first_selection': first, 'more_places': False, 'allow_next_place': False, 'detector_guard': True,
         'filter_conflict': conflict}
    d.update(kw)
    if legacy:  # 이 변경 전 기록: 다각형·바닥 검사·no_depth_hold_frames·로봇 위치 없음
        for k in ('enabled', 'polygon', 'floor_check', 'min_z_m', 'max_z_m', 'robot_xy'):
            d['arena'].pop(k)
        d.pop('no_depth_hold_frames')
    return d


SELECT_RAW = '{"verdict": "select", "id": 1, "reason": "캔 하나"}'
CAN = cand(1, 'can', 2.0, 3.0, 2.0)
REFLECTION = cand(2, 'can', -0.30, 3.0, -0.30, reason='outside_arena')  # 벽 너머 30 cm (반사 상)
WALL_BAND = cand(2, 'can', -0.10, 3.0, -0.10, reason='outside_arena')   # 벽 띠 (밖 0.05 ~ 0.15 m)


def normal():
    return rec(SELECT_RAW, [CAN], [REFLECTION], verdict='select', vlm_id=1, final='go', sel=1)


def filter_conflict(final='hold', hold='filter_conflict', conflict='요청 종류 can 후보 2 가 벽 띠에서 반사로 빠짐 '
               '(경계 밖 0.100 m ≤ 0.150 m)'):
    return rec(SELECT_RAW, [CAN], [WALL_BAND], verdict='select', vlm_id=1, final=final, sel=-1 if final == 'hold' else 1,
               hold=hold, conflict=conflict)


def absent():
    return rec('{"verdict": "absent", "reason": "캔 없음"}', [cand(1, 'pet', 1.0, 1.0, 1.0)], verdict='absent',
               hold='absent', test_type='unit_vlm_absent')


def write(tmp_path, recs):
    d = tmp_path / '20261205-VLMN-001'
    d.mkdir(parents=True, exist_ok=True)
    (d / 'mission.jsonl').write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in recs), encoding='utf-8')
    return str(tmp_path)


@pytest.fixture
def exe():
    e = recompute_vlm.find_vlm_recompute()
    if not e:
        pytest.skip('vlm_recompute 없음 (recycle_mission 빌드·source 필요)')
    return e


def run(tmp_path, recs, *extra):
    root = write(tmp_path, recs)
    out = tmp_path / 'r.json'
    code = recompute_vlm.main([root, '--out', str(out), *extra])
    return code, json.loads(out.read_text(encoding='utf-8'))['results']


# ---------------- 실행 파일 없이 ----------------

def test_no_records_exit_2(tmp_path, capsys):
    assert recompute_vlm.main([str(tmp_path)]) == 2  # 빈 폴더
    root = write(tmp_path, [{'type': 'run_start', 'run_id': 'x'}])
    assert recompute_vlm.main([root]) == 2  # vlm_select 없음
    assert recompute_vlm.main([str(tmp_path / 'none')]) == 2
    assert 'vlm_select 기록 없음' in capsys.readouterr().err


def test_parse_select_is_verifier_code():
    """원출력은 vlm_verifier 와 같은 함수로 읽는다 (복사본 아님)."""
    from recycle_perception_py import vlm_core
    assert recompute_vlm.vlm_core is vlm_core
    assert recompute_vlm.parse_raw(normal())[:2] == ('select', 1)
    assert recompute_vlm.parse_raw(rec(SELECT_RAW, [CAN], marked=[3]))[0] == 'error'  # 그리지 않은 번호
    assert recompute_vlm.parse_raw(rec('', [], verdict='none')) is None


def test_polygon_sha_matches_cpp_format():
    # C++ ostream precision 17 + ',' (target_select_step.cpp) — 4.434 → 4.4340000000000002
    import hashlib
    s = '0,0,4.4340000000000002,0,4.4340000000000002,6.3339999999999996,0,6.3339999999999996,'
    assert recompute_vlm.polygon_sha256(POLY) == hashlib.sha256(s.encode()).hexdigest()


def test_legacy_record_filled_from_params():
    sel = recompute_vlm.load_select_params(recompute_vlm.REPO_PARAMS)
    # 저장소 mission.yaml 의 다각형 (실물 SLAM 지도 경기장, #35) 으로 실행한 옛 기록이라고 본다
    poly = list(sel['arena']['polygon'])
    legacy = rec(SELECT_RAW, [CAN], legacy=True)
    legacy['arena']['polygon_sha256'] = recompute_vlm.polygon_sha256(poly)
    filled_rec, filled, warns = recompute_vlm.fill_from_params(legacy, sel)
    assert filled_rec['arena']['polygon'] == poly and not warns
    assert 'no_depth_hold_frames' in filled and filled_rec['no_depth_hold_frames'] == 3
    other = rec(SELECT_RAW, [CAN], legacy=True)
    other['arena']['polygon_sha256'] = 'f' * 64
    filled_rec, filled, warns = recompute_vlm.fill_from_params(other, sel)
    assert 'polygon' not in filled_rec['arena'] and warns


# ---------------- vlm_recompute (같은 C++ 판단 함수) ----------------

def test_match(tmp_path, exe, capsys):
    code, res = run(tmp_path, [normal(), filter_conflict(), absent()])
    assert code == 0, res
    assert [r['status'] for r in res] == ['match'] * 3
    assert all(r['method'] == '재계산' for r in res)
    assert res[0]['recomputed'] == {'vlm_verdict': 'select', 'vlm_id': 1, 'final_action': 'go', 'selected_id': 1,
                                    'hold_reason': ''}


def test_tampered_verdict_detected(tmp_path, exe, capsys):
    """기록된 VLM 답을 바꾸면 (원출력은 select) 불일치."""
    bad = normal()
    bad['vlm_verdict'] = 'ambiguous'
    code, res = run(tmp_path, [bad])
    assert code == 1 and res[0]['status'] == 'mismatch'
    assert any('vlm_verdict' in d for d in res[0]['diffs'])
    # 최종 행동만 바꿔도 (보류를 진행으로) 불일치
    bad = absent()
    bad.update(final_action='go', selected_id=1, hold_reason='')
    code, res = run(tmp_path, [bad])
    assert code == 1 and any('final_action' in d for d in res[0]['diffs'])
    # 반사 필터 제외 목록을 지워도 불일치
    bad = normal()
    bad['dropped'] = []
    bad['candidates'] = [CAN, dict(REFLECTION, reason=None)]
    code, res = run(tmp_path, [bad])
    assert code == 1 and any('후보' in d for d in res[0]['diffs'])


def test_filter_conflict_overrides_select(tmp_path, exe, capsys):
    """요청 종류가 벽 띠에서 빠졌으면 VLM 이 select 해도 보류 (filter_conflict). 진행으로 적힌 기록은 불일치."""
    code, res = run(tmp_path, [filter_conflict()])
    assert code == 0 and res[0]['recomputed']['hold_reason'] == 'filter_conflict'
    code, res = run(tmp_path, [filter_conflict(final='go', hold='', conflict='')])
    assert code == 1
    assert any('filter_conflict' in d for d in res[0]['diffs']) and any('final_action' in d for d in res[0]['diffs'])
    # 깊이 없는 요청 종류 탐지가 no_depth_hold_frames 이상 → 보류
    nd = rec(SELECT_RAW, [CAN], verdict='select', vlm_id=1, hold='filter_conflict',
             conflict='요청 종류 can 가 3D 위치 없이 3 프레임 탐지됨 (no_depth ≥ 3)', no_depth_frames={'can': 3})
    code, res = run(tmp_path, [nd])
    assert code == 0, res


def test_absent_holds(tmp_path, exe, capsys):
    code, res = run(tmp_path, [absent()])
    assert code == 0 and res[0]['recomputed']['final_action'] == 'hold'
    assert res[0]['recomputed']['hold_reason'] == 'absent'
    # 이미 하나를 수거한 뒤의 부재는 done (보류라고 적혀 있으면 불일치)
    done = absent()
    done['first_selection'] = False
    code, res = run(tmp_path, [done])
    assert code == 1 and res[0]['recomputed']['final_action'] == 'done'


def test_no_vlm_answer_and_arena_mismatch(tmp_path, exe, capsys):
    none = rec('', [], verdict='none', hold='vlm_error')
    outside = rec('', [], verdict='none', hold='arena_map_mismatch', robot=(-0.5, 3.0))
    outside['arena']['robot_in_arena'] = False
    code, res = run(tmp_path, [none, outside])
    assert code == 0, res
    wrong = rec('', [], verdict='none', hold='vlm_error', robot=(-0.5, 3.0))  # 로봇이 밖인데 vlm_error
    code, res = run(tmp_path, [wrong])
    assert code == 1 and res[0]['recomputed']['hold_reason'] == 'arena_map_mismatch'


def test_legacy_record_is_partial(tmp_path, exe, capsys):
    code, res = run(tmp_path, [rec(SELECT_RAW, [CAN], [REFLECTION], verdict='select', vlm_id=1, final='go', sel=1,
                                   legacy=True)])
    assert code == 0 and res[0]['method'] == '부분 재계산', res
    assert any('설정 파일 값' in n for n in res[0]['notes'])


def test_bag_input(tmp_path, exe, capsys):
    """bag /mission/run_log 의 vlm_select 로 재계산 (rosbag2_py 없으면 건너뜀)."""
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String
    uri = str(tmp_path / 'bag')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=uri, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    w.create_topic(rosbag2_py.TopicMetadata(0, '/mission/run_log', 'std_msgs/msg/String', 'cdr'))
    for k, r in enumerate([normal(), absent()]):
        w.write('/mission/run_log', serialize_message(String(data=json.dumps(r, ensure_ascii=False))), (310 + k) * 10**9)
    del w
    out = tmp_path / 'r.json'
    assert recompute_vlm.main([uri, '--out', str(out)]) == 0
    doc = json.loads(out.read_text(encoding='utf-8'))
    assert doc['source'] == 'bag /mission/run_log' and doc['counts'] == {'match': 2}
    # bag 에 기록이 없으면 --runs 폴더
    empty = str(tmp_path / 'empty')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=empty, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    w.create_topic(rosbag2_py.TopicMetadata(0, '/mission/run_log', 'std_msgs/msg/String', 'cdr'))
    del w
    assert recompute_vlm.main([empty]) == 2
    root = write(tmp_path / 'runs', [normal()])
    assert recompute_vlm.main([empty, '--runs', root, '--out', str(out)]) == 0
    assert json.loads(out.read_text(encoding='utf-8'))['source'].startswith('폴더')
