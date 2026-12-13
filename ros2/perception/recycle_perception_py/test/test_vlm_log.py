"""VLM 기록 필드 검사 (cv2 없이: vlm_core 만 쓴다)."""
import json
import os

from recycle_perception_py import vlm_core


def _rec(**kw):
    base = dict(seq=3, stamp=100.5, run_id='20261202-141503-eval-3', run_state='Pick/CONFIRM_TARGET',
                instruction='페트병 수거해', model='qwen3-vl:4b', requested='pet', answer='pet', accepted=True,
                enforce=True, reason='bottle', raw_output='{"label": "pet"}', latency_s=4.2,
                crop_box=(10, 20, 110, 120), position=(1.0, 2.0, 0.3), frame='map',
                image_topic='/camera/color/image_raw', image_stamp=99.9, image_frame='camera_color_optical_frame',
                crop_path='/tmp/x.jpg')
    base.update(kw)
    return vlm_core.log_record(**base)


def test_log_record_fields_and_json():
    r = _rec()
    for k in ('run_id', 'run_state', 'instruction', 'requested', 'answer', 'raw_output', 'image_topic',
              'image_stamp', 'image_frame', 'crop_path', 'prompt', 'seq', 'latency_s', 'crop_box', 'position'):
        assert k in r
    assert r['run_id'] == '20261202-141503-eval-3'
    assert r['crop_box'] == [10, 20, 110, 120]
    assert r['prompt'] == vlm_core.PROMPT
    back = json.loads(json.dumps(r, ensure_ascii=False))
    assert back['instruction'] == '페트병 수거해'


def test_run_state_is_task_and_action():
    # 미션 3계층: RUN 이면 "Task/ACTION", 아니면 상위 상태. task 없는 옛 메시지는 state 그대로
    assert vlm_core.run_state('RUN', 'Pick', 'CONFIRM_TARGET') == 'Pick/CONFIRM_TARGET'
    assert vlm_core.run_state('RUN', 'Search', '') == 'Search'
    assert vlm_core.run_state('IDLE', '', '') == 'IDLE'
    assert vlm_core.run_state('REOBSERVE') == 'REOBSERVE'
    assert vlm_core.run_state('') == ''
    assert _rec()['run_state'] == 'Pick/CONFIRM_TARGET'


def test_log_record_without_image():
    r = _rec(crop_box=None, image_stamp=None, crop_path=None, run_id='', answer='error', accepted=False)
    assert r['crop_box'] is None and r['image_stamp'] is None and r['crop_path'] == '' and r['run_id'] == ''


def test_run_dir_and_names(monkeypatch):
    assert vlm_core.run_dir('/r', '20261202-141503-eval-3') == os.path.join('/r', '20261202-141503-eval-3')
    assert vlm_core.run_dir('/r', '') == os.path.join('/r', vlm_core.NO_RUN)
    assert os.path.dirname(vlm_core.run_dir('/r', '../x')) == '/r'
    assert os.path.dirname(vlm_core.run_dir('/r', '..')) == '/r' and vlm_core.run_dir('/r', '..') != '/r/..'
    assert vlm_core.crop_filename(7, 12.5, 'pet', 'other') == '0007_12500000000_pet_other.jpg'
    monkeypatch.setenv('LV3_RUN_DIR', '/data/runs')
    assert vlm_core.default_log_dir() == '/data/runs'
    monkeypatch.delenv('LV3_RUN_DIR')
    assert vlm_core.default_log_dir() == os.path.expanduser('~/lv3_runs')


def test_inactive_run_goes_to_no_run(tmp_path):
    # run_active=false 면 회차 ID 가 남아 있어도 no_run 폴더에 쓴다
    rid = vlm_core.current_run_id('20261202-141503-eval-3', False)
    assert rid == ''
    assert vlm_core.current_run_id('20261202-141503-eval-3', True) == '20261202-141503-eval-3'
    counts = {}
    path, err = vlm_core.save_crop(str(tmp_path), rid, 1, 1.5, 'pet', 'pet', b'\xff\xd8jpg', counts, 200)
    assert err == '' and path.startswith(str(tmp_path / vlm_core.NO_RUN / 'vlm'))
    assert open(path, 'rb').read() == b'\xff\xd8jpg'  # 모델에 보낸 바이트 그대로
    assert vlm_core.append_jsonl(str(tmp_path), rid, 'vlm_log.jsonl', '{"a": 1}') == ''
    assert (tmp_path / vlm_core.NO_RUN / 'vlm_log.jsonl').read_text() == '{"a": 1}\n'


def test_oserror_does_not_raise(tmp_path):
    # log_dir 가 파일이라 폴더를 만들 수 없음 → 예외 없이 ('', 사유). 노드는 이 값으로 응답을 그대로 돌려준다
    blocker = tmp_path / 'file'
    blocker.write_text('x')
    path, err = vlm_core.save_crop(str(blocker), 'r1', 1, 0.0, 'can', 'can', b'jpg', {}, 200)
    assert path == '' and err
    assert vlm_core.append_jsonl(str(blocker), 'r1', 'vlm_log.jsonl', '{}') != ''
    # log_dir 를 끄면 아무것도 안 함
    assert vlm_core.save_crop('', 'r1', 1, 0.0, 'can', 'can', b'jpg', {}, 200) == ('', '')


def test_crop_cap_per_run(tmp_path):
    counts = {}
    saved = [vlm_core.save_crop(str(tmp_path), 'r1', i, float(i), 'can', 'can', b'j', counts, 3)[0] for i in range(5)]
    assert sum(1 for p in saved if p) == 3
    # 다른 회차는 따로 센다
    assert vlm_core.save_crop(str(tmp_path), 'r2', 9, 9.0, 'can', 'can', b'j', counts, 3)[0]
