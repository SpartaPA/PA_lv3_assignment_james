"""VLM 판단의 순수 로직 (ROS·네트워크 없이 테스트 가능)."""
import hashlib
import json
import math
import os
import re

LABELS = ('can', 'pet', 'carton', 'other')

# 물체는 받침대 위에 있다. 재관측 위치 오차로 자른 영상의 가운데에서 벗어나면 "바닥 위·가운데" 를 전제한
# 이전 문구는 종이팩을 other 로 답했다 (Isaac 2026-12-01: 어긋난 자르기 5개 중 2개 other → 이 문구로 5/5 carton).
PROMPT = (
    'This image is cropped from a recycling robot camera around one object, usually standing on a small box-shaped stand. '
    'Ignore the stand and its square marker tag. Classify the main object on top into exactly one label:\n'
    '- can: aluminum or steel beverage can (metal cylinder)\n'
    '- pet: plastic PET drink bottle (transparent or translucent bottle with a cap)\n'
    '- carton: paper milk or juice carton (rectangular paper box, often white or plain with a colored band, logo or printing)\n'
    '- other: none of the above, or no object\n'
    'Reply with JSON only: {"label": "<can|pet|carton|other>", "reason": "<short reason>"}'
)

# Ollama structured output 스키마 (format 필드)
SCHEMA = {
    'type': 'object',
    'properties': {
        'label': {'type': 'string', 'enum': list(LABELS)},
        'reason': {'type': 'string'},
    },
    'required': ['label'],
}


def project(point_cam, fx, fy, cx, cy):
    """광학 프레임(z 전방, x 오른쪽, y 아래)의 점을 픽셀로. 카메라 뒤면 None."""
    x, y, z = point_cam
    if not (z > 1e-6) or not all(map(math.isfinite, (x, y, z))):
        return None
    return fx * x / z + cx, fy * y / z + cy


def crop_box(u, v, z, f, width, height, size_m=0.25, min_px=96, max_px=400):
    """물체 크기 size_m 가 z 거리에서 차지할 정사각형 (u0, v0, u1, v1). 화면 밖이면 None."""
    side = int(min(max(f * size_m / z, min_px), max_px))
    if not (0 <= u < width and 0 <= v < height):
        return None
    u0 = int(min(max(u - side / 2, 0), max(width - side, 0)))
    v0 = int(min(max(v - side / 2, 0), max(height - side, 0)))
    return u0, v0, min(u0 + side, width), min(v0 + side, height)


def parse_answer(text):
    """모델 출력에서 라벨을 뽑는다. 실패하면 ('error', 이유)."""
    try:
        data = json.loads(text)
        label = str(data.get('label', '')).strip().lower()
        if label in LABELS:
            return label, str(data.get('reason', ''))
    except (ValueError, AttributeError):
        pass
    # JSON 이 깨졌을 때: 라벨 단어가 정확히 하나만 나오면 그것을 쓴다
    found = {w for w in re.findall(r'[a-z]+', text.lower()) if w in LABELS}
    if len(found) == 1:
        return found.pop(), 'JSON 아님, 단어로 판단'
    return 'error', '라벨을 읽을 수 없음'


def ollama_request(model, image_b64, keep_alive='10m'):
    """Ollama /api/chat 요청 본문."""
    return {
        'model': model,
        'messages': [{'role': 'user', 'content': PROMPT, 'images': [image_b64]}],
        'stream': False,
        'think': False,
        'format': SCHEMA,
        'options': {'temperature': 0},
        'keep_alive': keep_alive,
    }


# ---------------- 회차 기록 (/recycle/vlm_log, 입력 영상 저장) ----------------
NO_RUN = 'no_run'  # 회차 밖에서 받은 요청 (수동 호출 등)


def default_log_dir():
    """VLM 입력 영상·기록 기본 위치: $LV3_RUN_DIR 또는 ~/lv3_runs."""
    return os.path.expanduser(os.environ.get('LV3_RUN_DIR') or '~/lv3_runs')


def safe_name(s):
    """파일 이름에 쓸 수 있게 (영문·숫자·-_. 외는 _)."""
    return re.sub(r'[^A-Za-z0-9._-]', '_', str(s)).lstrip('.') or '_'  # '..' 로 위 폴더에 쓰지 않게


def run_dir(log_dir, run_id):
    """회차 폴더: <log_dir>/<run_id> (회차가 없거나 이름이 비면 no_run). mission_manager 의 run_dir_name 과 같은 규칙."""
    name = re.sub(r'[^A-Za-z0-9._-]', '_', str(run_id or '')).lstrip('.')
    return os.path.join(log_dir, name or NO_RUN)


def current_run_id(run_id, run_active):
    """/mission/status 로 받은 회차. 진행 중이 아니면 '' (→ no_run 폴더)."""
    return run_id if run_active and run_id else ''


def run_state(state, task='', action=''):
    """기록의 run_state: 미션 3계층 위치 'Task/ACTION' (예: Pick/CONFIRM_TARGET). RUN 이 아니면 상위 상태 (IDLE 등).

    task·action 이 없는 옛 MissionStatus (필드 없음) 는 state 그대로.
    """
    if task:
        return f'{task}/{action}' if action else task
    return state or ''


def save_crop(log_dir, run_id, seq, image_stamp, requested, label, jpg, counts, max_per_run):
    """모델에 보낸 JPEG 를 그대로 <log_dir>/<run_id>/vlm/ 에 저장. (경로, 오류) — 못 하면 경로 ''.

    counts = {회차 폴더: 저장 수} (호출하는 쪽이 들고 있음). 회차마다 max_per_run 장까지 (0 이하 = 무제한).
    디스크·권한 오류는 예외로 던지지 않는다 (판단 응답은 그대로 나가야 함).
    """
    if not log_dir or jpg is None:
        return '', ''
    folder = run_dir(log_dir, run_id)
    if max_per_run > 0 and counts.get(folder, 0) >= max_per_run:
        return '', f'회차당 저장 한도 {max_per_run} 장 넘음'
    path = os.path.join(folder, 'vlm', crop_filename(seq, image_stamp or 0.0, requested, label))
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'wb') as f:
            f.write(jpg)
    except OSError as e:
        return '', f'저장 실패 {path}: {e}'
    counts[folder] = counts.get(folder, 0) + 1
    return path, ''


def append_jsonl(log_dir, run_id, name, line):
    """<log_dir>/<run_id>/<name> 에 한 줄 덧붙인다. 오류 문자열 (성공이면 '') — 예외로 던지지 않는다."""
    if not log_dir:
        return ''
    path = os.path.join(run_dir(log_dir, run_id), name)
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'a', encoding='utf-8') as f:
            f.write(line + '\n')
    except OSError as e:
        return f'기록 실패 {path}: {e}'
    return ''


def crop_filename(seq, stamp_s, requested, label):
    """입력 영상 파일 이름: <순번>_<영상 시각 ns>_<요청>_<답>.jpg (순번으로 정렬·대조)."""
    return f'{seq:04d}_{int(round(stamp_s * 1e9))}_{safe_name(requested)}_{safe_name(label)}.jpg'


def log_record(*, seq, stamp, run_id, run_state, instruction, model, requested, answer, accepted, enforce, reason,
               raw_output, latency_s, crop_box, position, frame, image_topic, image_stamp, image_frame, crop_path,
               prompt=PROMPT):
    """/recycle/vlm_log 한 건 (dict). 회차 ID·입력 영상 출처·시각·질문·원출력을 같이 남겨 bag 으로 재계산할 수 있게.

    image_stamp = 판단에 쓴 영상의 header.stamp [s] (None = 영상 없음). crop_path = 저장한 입력 JPEG (없으면 '').
    """
    return {
        'seq': seq, 'stamp': stamp, 'run_id': run_id or '', 'run_state': run_state or '',
        'instruction': instruction or '', 'model': model, 'prompt': prompt,
        'requested': requested, 'answer': answer, 'accepted': bool(accepted), 'enforce': bool(enforce),
        'reason': reason, 'raw_output': raw_output, 'latency_s': latency_s,
        'image_topic': image_topic, 'image_stamp': image_stamp, 'image_frame': image_frame,
        'crop_box': list(crop_box) if crop_box is not None else None, 'crop_path': crop_path or '',
        'position': list(position), 'frame': frame,
    }


# ---------------- 대상 선택 (/recycle/vlm_select, set-of-mark) ----------------
# 후보마다 번호 상자를 컬러 영상에 그리고, 지시에 맞는 번호 하나를 고르게 하거나 보류하게 한다.
# 문구·종류 설명·벽 안내는 recycle_perception/config/perception.yaml (vlm_verifier.select_*) 한 곳에만 둔다.
# 문구 자리 표시: <INSTRUCTION> <REQUESTED> <CANDIDATES> <WALL_NOTE>
#   unmarked = 지시에 맞는 진짜 물품이 보이는데 번호 상자가 없음 (탐지·반사 필터가 놓침) → mission 은 보류
SELECT_VERDICTS = ('select', 'ambiguous', 'absent', 'unmarked')
PLACEHOLDERS = ('<INSTRUCTION>', '<REQUESTED>', '<CANDIDATES>', '<WALL_NOTE>')

SELECT_SCHEMA = {
    'type': 'object',
    'properties': {
        'verdict': {'type': 'string', 'enum': list(SELECT_VERDICTS)},
        'id': {'type': 'integer'},
        'reason': {'type': 'string'},
    },
    'required': ['verdict', 'id'],
}


def check_prompt(template):
    """문구 검사. 문제 없으면 '', 아니면 사유."""
    if not template or not template.strip():
        return 'select_prompt 가 비어 있음 (perception.yaml vlm_verifier.select_prompt)'
    missing = [k for k in PLACEHOLDERS if k not in template]
    return f'select_prompt 에 자리 표시 없음: {missing}' if missing else ''


def parse_class_text(items):
    """["can:설명", ...] → {종류: 설명}. 형식이 틀리면 ValueError."""
    out = {}
    for it in items:
        name, sep, text = str(it).partition(':')
        if not sep or not name.strip() or not text.strip():
            raise ValueError(f'select_class_text 형식은 "종류:설명": {it!r}')
        out[name.strip()] = text.strip()
    return out


def requested_text(classes, class_text, all_text):
    """요청 종류 → 문구. 비면 전부 수거 문구."""
    if not classes:
        return all_text
    return ' or '.join(class_text.get(c, c) for c in classes)


def build_select_prompt(template, instruction, classes, marks, class_text, wall_note, all_text):
    """marks = [(id, class_name)] (영상에 그린 후보)."""
    cands = ', '.join(f'{i}: {c}' for i, c in marks) if marks else '(none)'
    instr = instruction.strip() if instruction and instruction.strip() else '(no text) collect the requested object type'
    return (template.replace('<INSTRUCTION>', instr)
            .replace('<REQUESTED>', requested_text(classes, class_text, all_text))
            .replace('<CANDIDATES>', cands)
            .replace('<WALL_NOTE>', wall_note or ''))


def parse_select(text, valid_ids):
    """모델 출력 → (verdict, id, reason). 쓸 수 없으면 ('error', -1, 이유) — mission 은 보류한다.

    select 인데 id 가 valid_ids (영상에 그린 번호) 에 없으면 error. JSON 이 깨지면 판단하지 않는다 (추측 금지).
    """
    try:
        data = json.loads(text)
    except (ValueError, TypeError):
        return 'error', -1, 'JSON 아님'
    if not isinstance(data, dict):
        return 'error', -1, 'JSON 객체 아님'
    verdict = str(data.get('verdict', '')).strip().lower()
    reason = str(data.get('reason', ''))
    if verdict not in SELECT_VERDICTS:
        return 'error', -1, f'모르는 verdict: {verdict!r}'
    if verdict != 'select':
        return verdict, -1, reason
    raw_id = data.get('id')
    if isinstance(raw_id, bool) or not isinstance(raw_id, (int, float, str)):
        return 'error', -1, f'id 형식 오류: {raw_id!r}'
    try:
        f = float(raw_id)
    except ValueError:
        return 'error', -1, f'id 형식 오류: {raw_id!r}'
    if not math.isfinite(f) or f != int(f):
        return 'error', -1, f'id 형식 오류: {raw_id!r}'
    i = int(f)
    if i not in set(valid_ids):
        return 'error', -1, f'id {i} 는 그린 후보가 아님 ({sorted(valid_ids)})'
    return 'select', i, reason


def hold_reason(verdict):
    """VLM 답만 본 보류 사유 (select 면 ''). 최종 행동은 mission run_log 의 final_action·hold_reason."""
    if verdict == 'select':
        return ''
    if verdict in ('ambiguous', 'absent'):
        return verdict
    return 'filter_conflict' if verdict == 'unmarked' else 'vlm_error'


def select_options(model, seed, keep_alive):
    """영상을 뺀 요청 설정 (기록용과 요청 본문이 같은 값을 쓰게)."""
    return {'model': model, 'stream': False, 'think': False, 'format': SELECT_SCHEMA,
            'options': {'temperature': 0, 'seed': int(seed)}, 'keep_alive': keep_alive}


def ollama_select_request(model, prompt, image_b64, seed, keep_alive='10m'):
    """대상 선택용 Ollama /api/chat 요청 본문."""
    body = select_options(model, seed, keep_alive)
    body['messages'] = [{'role': 'user', 'content': prompt, 'images': [image_b64]}]
    return body


def sha256_hex(data):
    if isinstance(data, str):
        data = data.encode('utf-8')
    return hashlib.sha256(data).hexdigest()


def model_digest(tags_json, model):
    """Ollama /api/tags 응답에서 model 의 digest. 없으면 ''."""
    for m in (tags_json or {}).get('models', []):
        if model in (m.get('name'), m.get('model')):
            return str(m.get('digest', ''))
    return ''


def pick_image(buffer, stamp_s, tolerance_s):
    """[(촬영 시각 s, 영상, header)] 중 stamp_s 에 가장 가까운 것. 차이가 tolerance_s 를 넘거나 없으면 None."""
    if not buffer or not (stamp_s > 0):
        return None
    best = min(buffer, key=lambda e: abs(e[0] - stamp_s))
    return best if abs(best[0] - stamp_s) <= tolerance_s else None


def mark_box(box, uv, z, f, width, height, size_m, min_px, max_px):
    """후보 하나의 번호 상자 (u0, v0, u1, v1). box = 탐지 상자 (u_min, v_min, u_max, v_max), 모르면 -1.

    탐지 상자가 유효하면 영상 안으로 자른 것을 쓰고, 아니면 투영점 uv (거리 z, 초점 f) 중심의 size_m 정사각형.
    화면에 그릴 수 없으면 None.
    """
    u0, v0, u1, v1 = box
    if min(box) >= 0 and u1 > u0 and v1 > v0:
        u0, v0 = max(0, min(u0, width - 1)), max(0, min(v0, height - 1))
        u1, v1 = max(0, min(u1, width - 1)), max(0, min(v1, height - 1))
        return (u0, v0, u1, v1) if u1 > u0 and v1 > v0 else None
    if uv is None or not (z > 1e-6):
        return None
    u, v = uv
    if not (0 <= u < width and 0 <= v < height):
        return None
    half = int(min(max(f * size_m / z, min_px), max_px)) // 2
    return (max(0, int(u) - half), max(0, int(v) - half), min(width - 1, int(u) + half), min(height - 1, int(v) + half))


def draw_marks(bgr, marks, color=(0, 255, 255), font_scale=0.8):
    """marks = [(id, (u0, v0, u1, v1))] 를 번호 상자로 그린 사본. 원본은 바꾸지 않는다."""
    import cv2  # vlm_core 의 다른 함수는 cv2 없이 쓸 수 있게
    color = tuple(int(c) for c in color)
    out = bgr.copy()
    for i, (u0, v0, u1, v1) in marks:
        cv2.rectangle(out, (u0, v0), (u1, v1), color, 2)
        label = str(i)
        (tw, th), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, font_scale, 2)
        ty = v0 - 4 if v0 - th - 6 >= 0 else v0 + th + 4
        cv2.rectangle(out, (u0, ty - th - 4), (u0 + tw + 6, ty + base), (0, 0, 0), -1)
        cv2.putText(out, label, (u0 + 3, ty - 2), cv2.FONT_HERSHEY_SIMPLEX, font_scale, color, 2, cv2.LINE_AA)
    return out


def select_filename(seq, stamp_s, verdict):
    """대상 선택 입력 영상 이름: <순번>_<영상 시각 ns>_select_<답>.jpg"""
    return f'{seq:04d}_{int(round(stamp_s * 1e9))}_select_{safe_name(verdict)}.jpg'


def save_select_image(log_dir, run_id, filename, jpg):
    """<log_dir>/<run_id>/vlm/<filename> 에 저장 (회차당 한도 없음: max_crops_per_run 과 따로). (경로, 오류)."""
    if not log_dir:
        return '', 'log_dir 이 비어 있음 (기록 꺼짐)'
    if jpg is None:
        return '', '영상 없음'
    path = os.path.join(run_dir(log_dir, run_id), 'vlm', filename)
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'wb') as f:
            f.write(jpg)
    except OSError as e:
        return '', f'저장 실패 {path}: {e}'
    return path, ''
