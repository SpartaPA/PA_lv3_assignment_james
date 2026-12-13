"""replay_check.py 를 실제 bag 으로 (rosbag2_py · recycle_interfaces 가 있을 때만, 없으면 건너뜀).
VLA 재계산 행은 vla_recompute 실행 파일(recycle_vla 빌드)이 있을 때만 확인한다.

  source /opt/ros/lyrical/setup.bash && source ~/lv3_ws/install/setup.bash
  python3 -m pytest -q tools/metrics/tests/test_replay_bag.py
"""
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
import make_test_bag  # noqa: E402
import replay_check  # noqa: E402


@pytest.fixture(autouse=True)
def need_ros():
    # 모듈 수준 importorskip 은 launch_testing pytest 플러그인과 함께 쓰면 같은 폴더의 다른 시험까지 수집되지 않아서 시험마다 건너뜀
    pytest.importorskip('rosbag2_py')
    pytest.importorskip('recycle_interfaces.msg')


def rows_of(tmp_path, capsys, **kw):
    bag, runs = make_test_bag.make(str(tmp_path), **kw)
    code = replay_check.main([bag, runs, '--by', '시험', '--out', str(tmp_path / 'replay.json')])
    import json
    return code, json.loads((tmp_path / 'replay.json').read_text())['rows']


@pytest.mark.parametrize('storage', ['mcap', 'sqlite3'])
def test_bag_matches_run_folder(tmp_path, storage, capsys):
    bag, runs = make_test_bag.make(str(tmp_path), storage)
    msgs, info = replay_check.read_bag(bag)
    assert info['topics']['/mission/run_log'] == 9 and info['topics']['/mission/status'] == 7
    assert info['topics']['/safety/events'] == 3 and info['topics']['/vla/decision'] == 4  # window_open + step 3
    assert msgs['/mission/status'][0]['header']['stamp']['sec'] == 100
    assert replay_check.main([bag, runs, '--by', '시험', '--out', str(tmp_path / 'replay.md')]) == 0
    md = (tmp_path / 'replay.md').read_text()
    assert '불일치 0' in md and '| 방식 |' in md and '| 재현자 |' in md
    assert '| H | 0 아닌 /cmd_vel |' in md and '재계산' in md and '무결성' in md


def test_bag_run_log_mismatch_exit_1(tmp_path, capsys):
    code, rows = rows_of(tmp_path, capsys, mismatch=True)
    assert code == 1
    bad = [(r['run_id'], r['item'], r['method']) for r in rows if r['match'] is False]
    assert ('A', '결과', '무결성') in bad


def test_hold_followed_by_motion_is_mismatch(tmp_path, capsys):
    code, rows = rows_of(tmp_path, capsys, mismatch_hold=True)
    assert code == 1
    bad = {r['item'] for r in rows if r['match'] is False and r['run_id'] == 'H'}
    assert bad == {'0 아닌 /cmd_vel', 'navigate_to_pose 목표 수락'}


def test_vla_recompute_rows(tmp_path, capsys):
    if not replay_check.find_vla_recompute():
        pytest.skip('vla_recompute 없음 (recycle_vla 빌드·source 필요)')
    code, rows = rows_of(tmp_path, capsys)
    vla = [r for r in rows if r['source'] == 'vla_recompute']
    # bag /vla/decision 의 창 w1 step 2 개 (창 밖 step 은 빼고): joint_state 가 있어 둘 다 완전 재계산
    assert code == 0 and vla[0]['match'] is True and vla[0]['method'] == '재계산', vla
    assert '일치 2' in vla[0]['bag'] and '부분 0' in vla[0]['bag'] and '불일치 0' in vla[0]['bag']
    assert 'bag /vla/decision (bag window_open)' in vla[0]['note']
    code, rows = rows_of(tmp_path, capsys, mismatch_vla=True)
    assert code == 1
    bad = [r for r in rows if r['source'] == 'vla_recompute' and r['match'] is False]
    assert any('verdict' in r['note'] for r in bad)


def test_vla_recompute_from_bag_only(tmp_path, capsys):
    """회차 폴더에 vla.jsonl 이 없어도 bag 의 window_open·step 만으로 재계산."""
    if not replay_check.find_vla_recompute():
        pytest.skip('vla_recompute 없음 (recycle_vla 빌드·source 필요)')
    code, rows = rows_of(tmp_path, capsys, folder_vla=False)
    vla = [r for r in rows if r['source'] == 'vla_recompute']
    assert code == 0 and vla and vla[0]['run_id'] == 'A' and vla[0]['method'] == '재계산'
    assert '일치 2' in vla[0]['bag']


def test_vla_legacy_log_is_partial(tmp_path, capsys):
    """joint_state 없는 옛 기록: 형식 검사까지만 (부분 재계산), window_open 은 회차 폴더에서."""
    if not replay_check.find_vla_recompute():
        pytest.skip('vla_recompute 없음 (recycle_vla 빌드·source 필요)')
    code, rows = rows_of(tmp_path, capsys, legacy_vla=True)
    vla = [r for r in rows if r['source'] == 'vla_recompute']
    assert code == 0 and vla[0]['method'] == '부분 재계산'
    assert '일치 1' in vla[0]['bag'] and '부분 1' in vla[0]['bag'] and '폴더 window_open' in vla[0]['note']


def test_vlm_recompute_rows(tmp_path, capsys):
    """bag 에 vlm_select 가 없으면 회차 폴더 mission.jsonl 의 기록으로 VLM 선택 재계산 행을 만든다."""
    import recompute_vlm
    import test_recompute_vlm as t
    if not recompute_vlm.find_vlm_recompute():
        pytest.skip('vlm_recompute 없음 (recycle_mission 빌드·source 필요)')
    bag, runs = make_test_bag.make(str(tmp_path))
    hold = t.absent()
    hold['run_id'] = 'H'
    with open(os.path.join(runs, 'H', 'mission.jsonl'), 'a', encoding='utf-8') as f:
        f.write(__import__('json').dumps(hold, ensure_ascii=False) + '\n')
    out = tmp_path / 'replay.json'
    assert replay_check.main([bag, runs, '--by', '시험', '--out', str(out)]) == 0
    rows = [r for r in __import__('json').loads(out.read_text())['rows'] if r['source'] == 'vlm_recompute']
    assert len(rows) == 1 and rows[0]['run_id'] == 'H' and rows[0]['match'] is True and rows[0]['method'] == '재계산'
    assert '폴더 mission.jsonl' in rows[0]['note'] and 'absent → hold / absent' in rows[0]['bag']
