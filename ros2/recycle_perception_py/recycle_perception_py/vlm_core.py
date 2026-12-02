"""VLM 판단의 순수 로직 (ROS·네트워크 없이 테스트 가능)."""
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
