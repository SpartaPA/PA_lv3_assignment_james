"""sim 회차 기록 도구 검사: summarize.py 회차 집계, say.py 요청·회차 ID·기록 경로.

  python3 -m pytest -q sim/tests      # ROS·Isaac·Ollama 없이
"""
import json
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import say  # noqa: E402
import summarize  # noqa: E402


def test_run_start_without_run_end_counts_as_aborted():
    recs = [
        {'type': 'run_start', 'run_id': 'A', 'run_kind': 'eval', 'instruction': {'text': '캔 치워'}},
        {'type': 'cycle', 'run_id': 'A', 'cycle': 1, 'result': 'success'},
        {'type': 'run_end', 'run_id': 'A', 'outcome': 'success', 'interventions': []},
        {'type': 'run_start', 'run_id': 'B', 'run_kind': 'eval', 'instruction': {'text': '다 치워'}},
        {'type': 'cycle', 'run_id': 'B', 'cycle': 1, 'result': 'fail'},
        # B 는 run_end 없음 (SIGKILL)
    ]
    runs = summarize.tally_runs(recs)
    assert [r['run_id'] for r in runs] == ['A', 'B']
    assert runs[0]['outcome'] == 'success'
    assert runs[1]['outcome'] == 'aborted' and runs[1]['missing_end']
    assert 'unknown' in runs[1]['reason'] and runs[1]['run_kind'] == 'eval'
    assert runs[1]['instruction_text'] == '다 치워'
    # 분모(전체 시도) 는 run_start 수
    assert len(runs) == 2


def test_run_end_without_start_is_not_counted_twice():
    recs = [{'type': 'run_start', 'run_id': 'A'}, {'type': 'run_end', 'run_id': 'A', 'outcome': 'fail'},
            {'type': 'run_end', 'run_id': 'A', 'outcome': 'aborted'}]
    runs = summarize.tally_runs(recs)
    assert len(runs) == 1 and runs[0]['outcome'] == 'fail'  # 첫 run_end


def test_mission_logs_finds_new_and_old_layout(tmp_path):
    (tmp_path / 'R1').mkdir()
    (tmp_path / 'R1' / 'mission.jsonl').write_text('')
    (tmp_path / 'mission_old.jsonl').write_text('')
    found = [os.path.relpath(p, tmp_path) for p in summarize.mission_logs(str(tmp_path))]
    assert found == [os.path.join('R1', 'mission.jsonl'), 'mission_old.jsonl']


def test_collect_request_empty_lists_parse_as_yaml():
    # ros2 service call 은 요청을 YAML 로 읽는다. JSON 은 YAML 이므로 빈 목록·따옴표·한글이 그대로 들어가야 한다
    req = say.collect_request([], [], '다 "치워" 줘\'s', '{"action": "mission_start", "clear": true}')
    text = json.dumps(req, ensure_ascii=False)
    back = yaml.safe_load(text)
    assert back == {'classes': [], 'stations': [], 'instruction': '다 "치워" 줘\'s',
                    'interpretation': '{"action": "mission_start", "clear": true}'}
    req2 = say.collect_request(['pet'], ['Space2'], '구역 2 페트병', '')
    assert yaml.safe_load(json.dumps(req2, ensure_ascii=False))['stations'] == ['Space2']


def test_parse_run_id():
    out = ("waiting for service to become available...\nrequester: making request: ...\n\nresponse:\n"
           "recycle_interfaces.srv.Collect_Response(success=True, message='시작 (수거 대상: pet @ 모든 구역)', "
           "run_id='20261202-141503-eval-3')\n")
    assert say.parse_run_id(out) == '20261202-141503-eval-3'
    queued = "recycle_interfaces.srv.Collect_Response(success=True, message='대기 1번째', run_id='')"
    assert say.parse_run_id(queued) == ''
    assert say.parse_run_id('') == '' and say.parse_run_id(None) == ''


def test_say_log_goes_to_run_folder(monkeypatch):
    monkeypatch.setenv('LV3_RUN_DIR', '/root/lv3sim')
    assert say.say_log_command('20261202-141503-eval-3') == \
        'mkdir -p /root/lv3sim/20261202-141503-eval-3 && cat >> /root/lv3sim/20261202-141503-eval-3/say_log.jsonl'
    assert '/no_run' in say.say_log_command('')
    assert say.run_dir_name('../x') == '_x' and say.run_dir_name('..') == 'no_run'
    monkeypatch.delenv('LV3_RUN_DIR')
    assert say.say_log_command('r').startswith('mkdir -p "$HOME/lv3_runs"/r')
