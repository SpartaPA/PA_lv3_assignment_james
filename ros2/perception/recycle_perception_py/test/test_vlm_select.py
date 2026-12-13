"""VLM 대상 선택 (set-of-mark) 순수 로직: 문구 만들기 · 답 읽기 · 번호 상자 · 영상 시각 맞춤. ROS·Ollama 없이.

문구는 recycle_perception/config/perception.yaml 한 곳에만 있으므로 여기서도 그 파일을 읽는다.
"""
import json
import os

import numpy as np
import pytest
import yaml

from recycle_perception_py import vlm_core

YAML = os.path.join(os.path.dirname(__file__), '..', '..', 'recycle_perception', 'config', 'perception.yaml')


@pytest.fixture(scope='module')
def cfg():
    if not os.path.exists(YAML):
        pytest.skip('perception.yaml 없음 (소스 트리 밖)')
    with open(YAML, encoding='utf-8') as f:
        p = yaml.safe_load(f)['vlm_verifier']['ros__parameters']
    p['class_text'] = vlm_core.parse_class_text(p['select_class_text'])
    return p


def prompt(cfg, instruction, classes, marks):
    return vlm_core.build_select_prompt(cfg['select_prompt'], instruction, classes, marks, cfg['class_text'],
                                        cfg['select_wall_note'], cfg['select_all_text'])


# ---------------- 문구 ----------------
def test_yaml_prompt_is_valid(cfg):
    assert vlm_core.check_prompt(cfg['select_prompt']) == ''
    assert cfg['select_model'] and isinstance(cfg['select_seed'], int)
    assert 'acrylic' in cfg['select_wall_note']
    assert set(cfg['class_text']) == {'can', 'pet', 'carton'}
    assert '"unmarked"' in cfg['select_prompt']  # 번호 없는 진짜 물품 답
    assert 'only box' in cfg['select_prompt']    # 하나뿐인 상자를 고르도록 밀지 않는다


def test_check_prompt_rejects_empty_or_missing_placeholder():
    assert vlm_core.check_prompt('')
    assert vlm_core.check_prompt('<INSTRUCTION> <REQUESTED> <CANDIDATES>')  # <WALL_NOTE> 없음


def test_prompt_fills_all_placeholders(cfg):
    p = prompt(cfg, '캔 수거해줘', ['can'], [(1, 'can'), (2, 'pet')])
    assert 'Instruction: 캔 수거해줘' in p
    assert 'can (aluminum or steel beverage can)' in p
    assert '1: can, 2: pet' in p
    assert 'acrylic' in p
    for k in vlm_core.PLACEHOLDERS:
        assert k not in p


def test_prompt_without_marks_or_instruction(cfg):
    p = prompt(cfg, '', ['pet'], [])
    assert '(none)' in p  # 후보가 없어도 묻는다 (부재 판단)
    assert 'collect the requested object type' in p


def test_prompt_collect_all_is_not_ambiguous(cfg):
    assert 'NOT ambiguous' in prompt(cfg, '전부 치워줘', [], [(1, 'can'), (2, 'carton')])


def test_prompt_custom_template():
    t = 'I=<INSTRUCTION>|R=<REQUESTED>|C=<CANDIDATES>|W=<WALL_NOTE>'
    p = vlm_core.build_select_prompt(t, 'x', ['carton'], [(3, 'carton')], {'carton': 'paper box'}, '', 'all')
    assert p == 'I=x|R=paper box|C=3: carton|W='


def test_parse_class_text():
    assert vlm_core.parse_class_text(['can:metal can']) == {'can': 'metal can'}
    with pytest.raises(ValueError):
        vlm_core.parse_class_text(['can'])
    with pytest.raises(ValueError):
        vlm_core.parse_class_text([''])


# ---------------- 답 읽기 ----------------
@pytest.mark.parametrize('text,expected', [
    ('{"verdict": "select", "id": 2, "reason": "one can"}', ('select', 2, 'one can')),
    ('{"verdict": "SELECT", "id": "1"}', ('select', 1, '')),
    ('{"verdict": "select", "id": 1.0}', ('select', 1, '')),
    ('{"verdict": "ambiguous", "id": 0, "reason": "two cans"}', ('ambiguous', -1, 'two cans')),
    ('{"verdict": "absent", "id": 0}', ('absent', -1, '')),
    ('{"verdict": "ambiguous", "id": 1}', ('ambiguous', -1, '')),  # select 가 아니면 id 무시
    ('{"verdict": "unmarked", "id": 0, "reason": "can left of box"}', ('unmarked', -1, 'can left of box')),
])
def test_parse_select_valid(text, expected):
    assert vlm_core.parse_select(text, [1, 2]) == expected


@pytest.mark.parametrize('text', [
    '',                                          # 빈 출력
    'I think it is number 2',                    # JSON 아님 → 추측하지 않는다
    '[1, 2]',                                    # 객체 아님
    '{"verdict": "maybe", "id": 1}',             # 모르는 verdict
    '{"verdict": "select", "id": 3}',            # 그리지 않은 번호
    '{"verdict": "select", "id": 0}',
    '{"verdict": "select"}',                     # id 없음
    '{"verdict": "select", "id": true}',
    '{"verdict": "select", "id": 1.5}',
    '{"verdict": "select", "id": "two"}',
    '{"verdict": "select", "id": NaN}',
    '{"id": 1}',
])
def test_parse_select_garbage_is_error(text):
    verdict, i, reason = vlm_core.parse_select(text, [1, 2])
    assert verdict == 'error' and i == -1 and reason


def test_parse_select_no_candidates_cannot_select():
    assert vlm_core.parse_select('{"verdict": "select", "id": 1}', [])[0] == 'error'
    assert vlm_core.parse_select('{"verdict": "absent", "id": 0}', [])[0] == 'absent'


def test_hold_reason():
    assert vlm_core.hold_reason('select') == ''
    assert vlm_core.hold_reason('ambiguous') == 'ambiguous'
    assert vlm_core.hold_reason('absent') == 'absent'
    assert vlm_core.hold_reason('unmarked') == 'filter_conflict'
    assert vlm_core.hold_reason('error') == 'vlm_error'
    assert vlm_core.hold_reason('???') == 'vlm_error'


def test_select_request_body_and_options():
    body = vlm_core.ollama_select_request('qwen3-vl:4b', 'P', 'AAAA', 42)
    json.dumps(body)
    assert body['format']['properties']['verdict']['enum'] == ['select', 'ambiguous', 'absent', 'unmarked']
    assert body['messages'][0]['content'] == 'P' and body['messages'][0]['images'] == ['AAAA']
    assert body['options'] == {'temperature': 0, 'seed': 42} and body['think'] is False
    opts = vlm_core.select_options('qwen3-vl:4b', 42, '10m')
    assert 'messages' not in opts and opts['options']['seed'] == 42  # 기록용: 영상 없음


def test_model_digest_and_sha():
    tags = {'models': [{'name': 'qwen3-vl:4b', 'digest': 'abc'}, {'name': 'x', 'digest': 'y'}]}
    assert vlm_core.model_digest(tags, 'qwen3-vl:4b') == 'abc'
    assert vlm_core.model_digest(tags, 'none') == ''
    assert vlm_core.model_digest({}, 'none') == ''
    assert vlm_core.sha256_hex('a') == vlm_core.sha256_hex(b'a')
    assert len(vlm_core.sha256_hex(b'')) == 64


# ---------------- 영상 시각 맞춤 ----------------
def test_pick_image_by_capture_stamp():
    buf = [(10.00, 'a', None), (10.033, 'b', None), (10.066, 'c', None)]
    assert vlm_core.pick_image(buf, 10.04, 0.1)[1] == 'b'
    assert vlm_core.pick_image(buf, 10.5, 0.1) is None   # 너무 멂 → error (보류)
    assert vlm_core.pick_image([], 10.0, 0.1) is None
    assert vlm_core.pick_image(buf, 0.0, 0.1) is None    # 촬영 시각 모름


# ---------------- 번호 상자 ----------------
def test_mark_box_uses_detector_box_clamped():
    assert vlm_core.mark_box((10, 20, 50, 80), None, 0.0, 500, 640, 480, 0.2, 40, 300) == (10, 20, 50, 80)
    assert vlm_core.mark_box((600, 400, 700, 500), None, 0.0, 500, 640, 480, 0.2, 40, 300) == (600, 400, 639, 479)


def test_mark_box_from_projection():
    # 탐지 상자 없음 (-1) → 투영점 중심 정사각형 (0.2 m × 500 px / 1 m = 100 px)
    assert vlm_core.mark_box((-1, -1, -1, -1), (320, 240), 1.0, 500, 640, 480, 0.2, 40, 300) == (270, 190, 370, 290)
    assert vlm_core.mark_box((0, 0, 0, 0), (320, 240), 1.0, 500, 640, 480, 0.2, 40, 300) == (270, 190, 370, 290)
    # min_px / max_px
    assert vlm_core.mark_box((-1,) * 4, (320, 240), 10.0, 500, 640, 480, 0.2, 40, 300) == (300, 220, 340, 260)


def test_mark_box_not_in_view():
    assert vlm_core.mark_box((-1, -1, -1, -1), None, 0.0, 500, 640, 480, 0.2, 40, 300) is None
    assert vlm_core.mark_box((-1, -1, -1, -1), (700, 240), 1.0, 500, 640, 480, 0.2, 40, 300) is None


def test_draw_marks_copies_and_draws():
    pytest.importorskip('cv2')
    img = np.zeros((120, 160, 3), np.uint8)
    out = vlm_core.draw_marks(img, [(1, (20, 30, 60, 90)), (12, (90, 10, 150, 110))], (0, 0, 255), 0.5)
    assert img.sum() == 0  # 원본은 그대로
    assert out.shape == img.shape and out.sum() > 0
    assert tuple(out[60, 20]) == (0, 0, 255)  # 상자 왼쪽 변, 설정한 색


def test_select_filename_and_save_has_no_budget(tmp_path):
    name = vlm_core.select_filename(3, 1.5, 'q')
    assert name == '0003_1500000000_select_q.jpg'
    for _ in range(3):  # max_crops_per_run 과 무관하게 매번 저장
        path, err = vlm_core.save_select_image(str(tmp_path), 'r1', name, b'jpg')
        assert err == '' and open(path, 'rb').read() == b'jpg'
    assert path == os.path.join(str(tmp_path), 'r1', 'vlm', name)
    assert vlm_core.save_select_image('', 'r1', name, b'jpg')[1]  # 기록 꺼짐 → 오류 (평가 회차면 보류)
