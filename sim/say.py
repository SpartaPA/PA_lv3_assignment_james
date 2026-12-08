#!/usr/bin/env python3
"""자연어 명령 → VLM(Ollama) 이 정해진 동작 중 하나로 해석 → 시뮬레이션 로봇에 실행. sim/say.sh 가 부른다.

VLM 은 아래 동작·장소 중에서만 고른다 (JSON 스키마 enum). 고른 결과를 보여 주고, 움직이는 동작은 확인 후 실행.
검증: VLM 이 확실하지 않다고 하거나(clear=false), 해석한 종류·구역·장소가 문장에 없는 말이면 실행하지 않고
"다시 말씀해 주세요" 와 되물을 질문을 출력한다 (종료 코드 3). 멈춤·위험 말은 VLM 없이 바로 처리한다.
실제 이동은 Nav2(경로 계획·장애물 회피) → collision_monitor → Safety Gate 를 그대로 거친다.
E-stop 해제(/safety/reset) 는 사람만 한다 (여기서는 하지 않음).

기록: 수거 지시는 원문과 해석기 원출력을 /mission/collect 에 같이 보내 회차 기록(/mission/instruction)에 남긴다.
해석할 때마다 원문·모델 원출력·해석 결과·실행 여부를 회차 폴더 $LV3_RUN_DIR/<run_id>/say_log.jsonl 에 덧붙인다
(회차가 정해지지 않은 해석·되묻기·대기열은 <뿌리>/no_run/). 멈춤·E-stop 은 보낸 뒤 'sent' 로 남긴다.

  동작      go(장소로 이동) | collect(지정 종류[·구역]만 수거, /mission/collect) | mission_start(전부 수거) | mission_stop
            | estop | ask(카메라 장면 질문) | scan(전체 스캔, 실물만) | none(해석 불가)
  장소      start, Space1~3 (관측 자세), bin_can·bin_pet·bin_carton (수거함 앞 확인 자세)
"""
import argparse
import json
import math
import os
import re
import shlex
import subprocess
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_mission_params  # noqa: E402  (observe_pose)
import p3_assets  # noqa: E402


SPOT_STANDOFF = 0.35  # 바닥 구역: 구역 중심에서 이만큼 앞에 서서 바라본다 [m]
BIN_STANDOFF = 0.45   # 바닥 배치 수거함: 수거함 중심에서 이만큼 앞 (0.75 면 수거함 앞 짧은 내벽 I1 뒤에 선다) [m]
MISSION_YAML = os.path.join(HERE, '..', 'ros2', 'mission', 'recycle_mission', 'config', 'mission.yaml')
OVERVIEW_SCAN = os.path.abspath(os.path.join(HERE, '..', 'tools', 'overview_scan', 'overview_scan.py'))


def find_key(node, key):
    """중첩 dict 에서 key 의 첫 값 (없으면 None)."""
    if isinstance(node, dict):
        if key in node:
            return node[key]
        for v in node.values():
            found = find_key(v, key)
            if found is not None:
                return found
    return None


def real_map_transform(size, flip=False, mission_yaml=MISSION_YAML):
    """에셋 좌표 (x, y, yaw) → 실물 SLAM 지도 좌표로 바꾸는 함수와 설명 문자열.
    실물 경기장 외벽 사각형 (mission.yaml vlm_select.arena.polygon, 지도를 다시 만들면 같이 바뀜) 의 가운데·긴 변에
    에셋 경기장의 가운데·x 축(긴 변)을 맞춘다. 크기 차이(외벽 2.25 × 1.91 vs 2.28 × 1.93 m)는 무시한다.
    경기장 벽은 앞뒤(180°) 대칭이라 지도만으로는 방향을 정할 수 없다 → flip=True 면 180° 돌린다
    (수거함이 지도에서 어느 쪽인지 사람이 확인해서 정함)."""
    import yaml
    with open(mission_yaml) as f:
        poly = find_key(find_key(yaml.safe_load(f), 'vlm_select'), 'arena')['polygon']
    pts = [(poly[i], poly[i + 1]) for i in range(0, 8, 2)]
    mx, my = sum(p[0] for p in pts) / 4, sum(p[1] for p in pts) / 4
    e01 = (pts[1][0] - pts[0][0], pts[1][1] - pts[0][1])
    e12 = (pts[2][0] - pts[1][0], pts[2][1] - pts[1][1])
    if math.hypot(*e01) >= math.hypot(*e12):  # 긴 변
        ex, ey = e01
    else:
        ex, ey = e12
    if ex < 0:  # flip=False 면 에셋 +x 가 지도 +x 쪽
        ex, ey = -ex, -ey
    th = math.atan2(ey, ex)
    if flip:
        th += math.pi
    cx, cy = size[0] / 2, size[1] / 2
    c, s = math.cos(th), math.sin(th)

    def to_map(x, y, yaw):
        dx, dy = x - cx, y - cy
        return (mx + c * dx - s * dy, my + s * dx + c * dy, math.atan2(math.sin(yaw + th), math.cos(yaw + th)))
    return to_map, f'실물 SLAM 지도 (경기장 가운데 {mx:.2f}, {my:.2f}, 회전 {math.degrees(th):.1f}°, flip={int(flip)})'


def places():
    """장소 이름 → (x, y, yaw) map.
    받침대 배치: 미션과 같은 규칙 (make_mission_params.observe_pose, bin_verify_pose).
    바닥 배치 (12-03 에셋): 구역은 시작 위치 쪽에서 SPOT_STANDOFF 앞, 수거함은 경기장 안쪽에서 BIN_STANDOFF 앞.
    SAY_FRAME=real (sim/say_real.sh) 이면 실물 SLAM 지도 좌표로 바꾼다 (REAL_FLIP=1 이면 180° 반대)."""
    a = p3_assets.arena()
    sx, sy, _ = a['robot_start']
    out = {'start': a['robot_start']}
    for st in a['stands']:
        out[st['name']] = tuple(make_mission_params.observe_pose(st, a['walls']))
    for sp in a['floor_spots']:
        px, py = sp['xy']
        dx, dy = px - sx, py - sy
        d = math.hypot(dx, dy)
        out[sp['name']] = (px - SPOT_STANDOFF * dx / d, py - SPOT_STANDOFF * dy / d, math.atan2(dy, dx))
    for b in a['bins']:
        name = 'bin_' + b['class']
        bx, by = b['xy']
        if a['stands']:
            out[name] = (bx + 0.75, by, math.pi)  # bin_verify_pose 와 같음
        elif bx > a['size'][0] / 2:  # 동쪽 벽 수거함 → 서쪽에서 동쪽을 본다
            out[name] = (bx - BIN_STANDOFF, by, 0.0)
        else:
            out[name] = (bx + BIN_STANDOFF, by, math.pi)
    if os.environ.get('SAY_FRAME') == 'real':
        to_map, _ = real_map_transform(a['size'], os.environ.get('REAL_FLIP') == '1')
        out = {k: to_map(*v) for k, v in out.items()}
    return out


# 미션이 안 떠 있으면 ros2 service call 이 서비스를 끝없이 기다린다 → 10 s 뒤 알리고 끝냄 (멈출 미션이 없음)
MISSION_STOP = ('timeout 10 ros2 service call /mission/stop std_srvs/srv/Trigger'
                ' || echo "/mission/stop 응답 없음 (미션이 안 떠 있음). 팔·바퀴를 바로 세우려면 “위험해” (E-stop)"')
ACTIONS = ['go', 'collect', 'mission_start', 'mission_stop', 'estop', 'ask', 'scan', 'none']
CLASSES = ['can', 'pet', 'carton']
_ARENA = p3_assets.arena()
# 받침대 이름, 받침대가 없는 바닥 배치(12-03 에셋)면 바닥 구역 이름
STATIONS = [st['name'] for st in _ARENA['stands']] or [sp['name'] for sp in _ARENA['floor_spots']]
SYSTEM = """너는 분리수거 로봇의 명령 해석기다. 사용자 문장을 아래 JSON 으로만 답한다.
action: go(장소로 이동) | collect(특정 종류만 수거: "페트병 수거해", "캔 치워줘")
        | mission_start(종류를 말하지 않고 전부 수거: "다 치워", "정리해") | mission_stop(멈춰, 그만)
        | estop(비상정지, 위험) | ask(카메라로 보이는 것 질문)
        | scan(제자리에서 팔을 들어 경기장 전체를 찍고 수거함·쓰레기 위치 지도 만들기: "전체 스캔해", "둘러봐")
        | none(해석 불가)
place: go 일 때 장소. start(시작 구역), Space1·Space2·Space3(받침대 1·2·3), bin_can(캔 수거함), bin_pet(페트 수거함),
       bin_carton(종이팩 수거함). go 가 아니면 "".
classes: collect 일 때 수거할 종류. can(알루미늄·음료 캔), pet(페트병·플라스틱 병), carton(우유팩·종이팩). 아니면 [].
stations: collect 일 때 사용자가 구역(받침대)을 말했으면 그 구역 Space1·Space2·Space3 (구역 1·2·3). 말하지 않았으면 [].
question: ask 일 때 카메라에 물을 질문 (한국어). 아니면 "".
clear: 문장이 무엇을(종류·장소)·어떻게 할지 하나로 분명하면 true. 무엇인지 모르는 물건, 없는 장소, 여러 뜻으로 읽힘,
       허용 동작 밖이면 false (추측해서 채우지 말 것).
reask: clear 가 false 일 때 사용자에게 되물을 짧은 한국어 질문. 아니면 "".
reason: 그렇게 해석한 이유 한 문장."""

# 해석 결과가 문장에 근거가 있는지 (VLM 이 추측으로 채운 종류·구역·장소를 막는다)
CLASS_WORDS = {'can': ['캔', '깡통', 'can'], 'pet': ['페트', '병', '플라스틱', '생수', 'pet', 'bottle'],
               'carton': ['우유', '종이팩', '종이 팩', '팩', '주스', '카톤', 'carton', 'milk']}
# 한국어 수사 일·이·삼 은 조사·다른 낱말에 흔해 쓰지 않는다 (숫자, 하나·둘·셋, 첫·두·세 번째)
STATION_WORDS = {'Space1': ['1', '하나', '첫번째', '첫구역'], 'Space2': ['2', '둘', '두번째'], 'Space3': ['3', '셋', '세번째']}
ZONE_WORDS = ['구역', '공간', 'space', '받침대', '번째']
ALL_WORDS = ['다치워', '다수거', '다정리', '다주워', '전부', '모두', '전체', '싹', '정리', '몽땅', '남김없이', '모든']
POINT_WORDS = ['저거', '이거', '그거', '저것', '이것', '그것', '저기있는', '여기있는']
STOP_WORDS = ['멈춰', '멈춰라', '정지', '그만', '스톱', 'stop']
# 장면 질문 ("앞에 뭐가 보여?") 은 말 해석을 건너뛰고 바로 카메라 질문 (해석만 27~42 s 걸려 멈춘 것처럼 보였음)
SCENE_WORDS = ['보여', '보이', '뭐가있', '뭐있', '무엇이있', '뭐가놓', '뭐야', '뭐지', '무엇인']
ACTION_WORDS = ['수거', '치워', '치우', '정리', '주워', '집어', '옮겨', '가줘', '가라', '로가', '으로가', '멈', '정지']
ESTOP_WORDS = ['위험', '비상', '긴급']
# 전체 스캔은 해석 없이 바로 ("전체" 가 ALL_WORDS 라 VLM 이 전부 수거로 읽을 수 있음)
SCAN_WORDS = ['스캔', '둘러봐', '둘러보', '훑어', 'scan']


def grounded(cmd, text):
    """해석이 문장에 근거하는가. (True, '') 또는 (False, 되물을 말)."""
    t = text.lower().replace(' ', '')
    has = lambda words: any(w.lower().replace(' ', '') in t for w in words)  # noqa: E731
    if cmd['action'] == 'collect':
        for c in cmd.get('classes') or []:
            if not has(CLASS_WORDS[c]):
                return False, f'"{c}" 로 해석했지만 문장에 그 물건 말이 없습니다. 무엇을 수거할까요? (캔 / 페트병 / 우유팩)'
    if cmd['action'] in ('collect', 'mission_start', 'go') and has(POINT_WORDS) and not cmd.get('classes'):
        return False, '"저거·이거" 가 무엇인지 모르겠습니다. 물건 이름으로 말해 주세요 (캔 / 페트병 / 우유팩, 또는 "다 치워")'
    if cmd['action'] == 'mission_start' and not has(ALL_WORDS):
        return False, '전부 수거할까요, 특정 물건만 수거할까요? (예: "다 치워" / "우유팩 수거해줘")'
    zone_said = has(ZONE_WORDS)
    stations = cmd.get('stations') or []
    if cmd['action'] == 'collect' and stations and not zone_said:
        return False, '구역을 말하지 않았는데 구역이 정해졌습니다. 어느 구역인가요? (1·2·3, 또는 "모든 구역")'
    if cmd['action'] == 'collect' and zone_said and not stations:
        return False, '구역을 말한 것 같은데 알아듣지 못했습니다. 구역 1·2·3 중 어디인가요?'
    for st in stations:
        if not has(STATION_WORDS[st]):
            return False, f'{st} 로 해석했지만 문장의 구역 번호와 맞지 않습니다. 구역 1·2·3 중 어디인가요?'
    if cmd['action'] == 'scan' and not has(SCAN_WORDS + ['찍어', '촬영', '살펴']):
        return False, '전체 스캔을 할까요? (예: "전체 스캔해")'
    if cmd['action'] == 'go':
        place = cmd.get('place', '')
        if place.startswith('Space') and not (has(ZONE_WORDS) and has(STATION_WORDS[place])):
            return False, '어느 구역으로 갈까요? (구역 1·2·3)'
        if place.startswith('bin_') and not (has(['수거함', '통', 'bin']) and has(CLASS_WORDS[place[4:]])):
            return False, '어느 수거함으로 갈까요? (캔 / 페트 / 우유팩)'
        if place == 'start' and not has(['시작', '처음', '출발', '원래', 'start', '홈']):
            return False, '어디로 갈까요? (시작 위치 / 구역 1·2·3 / 수거함)'
    return True, ''


RUN_ID_RE = re.compile(r"run_id='([^']*)'")


def parse_run_id(service_output):
    """ros2 service call 출력 (…Collect_Response(success=True, message='…', run_id='…')) 에서 회차 ID. 없으면 ''."""
    m = RUN_ID_RE.search(service_output or '')
    return m.group(1) if m else ''


def collect_request(classes, stations, text, raw):
    """/mission/collect 요청 (YAML 로 읽히는 JSON). 종류·구역이 비면 전부 수거 (/mission/start 와 같음)."""
    return {'classes': list(classes), 'stations': list(stations), 'instruction': text, 'interpretation': raw}


def run_dir_name(run_id):
    """회차 폴더 이름 (mission_master run_dir_name 과 같은 규칙). 회차가 없으면 no_run."""
    return re.sub(r'[^A-Za-z0-9._-]', '_', run_id or '').lstrip('.') or 'no_run'


def say_log_command(run_id):
    """해석 기록을 회차 폴더 <뿌리>/<run_id>/say_log.jsonl 에 덧붙이는 셸 명령 (stdin 으로 한 줄).
    뿌리는 $LV3_RUN_DIR (sim/say.sh 가 미션·VLM 과 같은 $ROS_WORK 로 줌), 없으면 ROS 쪽의 ~/lv3_runs.
    ROS 쪽(native = 이 PC, docker = 컨테이너)에서 쓰므로 mission_master·vlm_verifier 와 같은 파일 시스템이다."""
    root = os.environ.get('LV3_RUN_DIR')
    d = (shlex.quote(root) if root else '"$HOME/lv3_runs"') + '/' + shlex.quote(run_dir_name(run_id))
    return f'mkdir -p {d} && cat >> {d}/say_log.jsonl'


T_INPUT = None  # 지시를 받은 시각 (벽시계 epoch, main 첫 줄). 사이클 타임 t0 (명세 7절: 최초 지시 입력)


def say_log(entry, ctx, run_id=''):
    """해석 기록 한 줄 (JSONL). ctx = (container, domain). 기록 실패는 명령 실행을 막지 않는다.
    t = 기록한 시각, t_input = 지시를 받은 시각 (tools/metrics 가 사이클 타임 t0 로 쓴다)."""
    line = json.dumps(dict(entry, run_id=run_id, t=time.time(), t_input=T_INPUT,
                           wall=time.strftime('%Y-%m-%dT%H:%M:%S%z')), ensure_ascii=False) + '\n'
    try:
        if ros(ctx[0], ctx[1], say_log_command(run_id), stdin_text=line, quiet=True) != 0:
            print('(해석 기록 실패)', file=sys.stderr)
    except OSError as e:
        print(f'(해석 기록 실패: {e})', file=sys.stderr)


def interpret(text, url, model, names, with_raw=False):
    """해석 결과 (cmd, 걸린 시간). with_raw=True 면 모델 원출력도 (cmd, dt, raw)."""
    schema = {'type': 'object', 'required': ['action', 'place', 'classes', 'stations', 'question', 'clear', 'reask',
                                             'reason'], 'properties': {
        'action': {'type': 'string', 'enum': ACTIONS}, 'place': {'type': 'string', 'enum': names + ['']},
        'classes': {'type': 'array', 'items': {'type': 'string', 'enum': CLASSES}},
        'stations': {'type': 'array', 'items': {'type': 'string', 'enum': STATIONS}},
        'question': {'type': 'string'}, 'clear': {'type': 'boolean'}, 'reask': {'type': 'string'},
        'reason': {'type': 'string'}}}
    body = {'model': model, 'stream': False, 'think': False, 'format': schema, 'options': {'temperature': 0},
            'keep_alive': '10m', 'messages': [{'role': 'system', 'content': SYSTEM}, {'role': 'user', 'content': text}]}
    req = urllib.request.Request(url.rstrip('/') + '/api/chat', json.dumps(body).encode(),
                                 {'Content-Type': 'application/json'})
    t = time.time()
    out = json.load(urllib.request.urlopen(req, timeout=90))['message']['content']
    try:
        cmd = json.loads(out)
        if not isinstance(cmd, dict):
            raise ValueError('JSON 객체가 아님')
    except ValueError:  # 빈 답·깨진 JSON (qwen3-vl:4b 가 "저거 치워" 에 37 s 뒤 빈 답) → 실행하지 않고 되묻기
        cmd = {'action': 'none', 'place': '', 'classes': [], 'stations': [], 'question': '', 'clear': False,
               'reask': '', 'reason': f'해석 결과가 JSON 이 아님: {out[:120]!r}'}
        return (cmd, time.time() - t, out) if with_raw else (cmd, time.time() - t)
    # 스키마를 어긴 답은 실행하지 않는다
    classes = cmd.get('classes') or []
    bad = (cmd.get('action') not in ACTIONS or (cmd['action'] == 'go' and cmd.get('place') not in names)
           or (cmd['action'] == 'collect' and (not classes or any(c not in CLASSES for c in classes)))
           or any(n not in STATIONS for n in cmd.get('stations') or []))
    if bad:
        cmd = {'action': 'none', 'place': '', 'classes': [], 'stations': [], 'question': '', 'clear': False,
               'reask': '', 'reason': f'해석 결과가 허용 범위 밖: {out[:120]}'}
    return (cmd, time.time() - t, out) if with_raw else (cmd, time.time() - t)


def ros(container, domain, command, interactive=False, capture=None, stdin_text=None, quiet=False, nav=False):
    """ROS 명령 실행. sim/common.sh 가 넘긴 SIM_MODE·ENV_ROS 를 쓴다 (native = 이 PC, docker = 컨테이너).
    capture 에 list 를 주면 출력을 화면에 그대로 보이면서 그 list 에도 덧붙인다.
    stdin_text 를 주면 명령의 표준 입력으로 보낸다 (quiet = 출력 숨김).
    nav=True 면 NAV_ENV_ROS 가 있을 때 그것을 쓴다 (실물: Wi-Fi 중계 뒤 노트북 안 Nav2 도메인, sim/common.sh)."""
    env = os.environ.get('ENV_ROS') or (f'export ROS_DOMAIN_ID={domain} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; '
                                         'source /root/lv3_ws/install/setup.bash')
    if nav and os.environ.get('NAV_ENV_ROS'):
        env = os.environ['NAV_ENV_ROS']
    if os.environ.get('SIM_MODE', 'native') == 'native':
        argv = ['bash', '-c', env + '; ' + command]
    else:
        argv = (['docker', 'exec'] + (['-it'] if interactive and sys.stdin.isatty() else []) +
                [container, 'bash', '-c', env + '; ' + command])
    if stdin_text is not None:
        if argv[0] == 'docker':
            argv.insert(2, '-i')
        out = subprocess.DEVNULL if quiet else None
        return subprocess.run(argv, input=stdin_text, text=True, stdout=out, stderr=out).returncode
    if capture is None:
        return subprocess.call(argv)
    p = subprocess.run(argv, stdout=subprocess.PIPE, text=True)
    sys.stdout.write(p.stdout)
    capture.append(p.stdout)
    return p.returncode


def run_scan(args, log, ctx):
    """
    전체 스캔 (tools/overview_scan): 위치 → 팔 들고 joint1 회전 촬영 → 태그·VLM 분석 → (두 번째 자리) → Nav2 경로. 실물만.

    시작 자리에서 수거함 태그를 다 못 찾으면 수거함 줄 앞 약 1 m 두 번째 자리로 바퀴로 옮겨 한 번 더 찍고
    두 자리 사진을 함께 분석한다 (SCAN_SECOND_VIEW=0 이면 하지 않음). 태그 실측 크기는 SCAN_TAG_SIZE [m].
    SCAN_NO_VLM=1 이면 수거함 태그만 찾는다 (물품 VLM 생략).
    결과 폴더 <뿌리>/scans/<시각>/ (summary.json, contact.jpg, map.png, paths.json, 두 번째 자리는 view2/).
    """
    if os.environ.get('REAL_ROBOT') != '1':
        print('전체 스캔은 실물 로봇에서만 (sim/say_real.sh). 시뮬레이션 지도 좌표는 아직 없음')
        return 2
    root = os.environ.get('LV3_RUN_DIR') or os.path.expanduser('~/lv3_runs')
    out = os.path.join(root, 'scans', time.strftime('%Y%m%d_%H%M%S'))
    second = os.environ.get('SCAN_SECOND_VIEW', '1') != '0'
    if second:
        wheels = '수거함 태그를 다 못 찾으면 수거함 앞 약 1 m 로 바퀴로 옮겨 한 번 더 찍음. '
    else:
        wheels = '바퀴는 안 움직임. '
    what = ('제자리에서 팔을 위로 뻗고 joint1 을 돌려 여러 장 촬영 → 수거함 태그·쓰레기 위치·경로 지도 (팔 주변 비우기). '
            + wheels + f'결과 {out}')
    if not args.yes:
        try:
            if input(f'{what} — 실행할까요? [y/N] ').strip().lower() not in ('y', 'yes', 'ㅛ'):
                print('취소')
                say_log(dict(log, decision='cancelled'), ctx)
                return 1
        except EOFError:
            print('확인 입력이 없어 취소 (-y 로 생략 가능)')
            say_log(dict(log, decision='cancelled'), ctx)
            return 1
    say_log(dict(log, decision='started (overview_scan)', scan_dir=out), ctx)
    container, domain = ctx
    scan = f'python3 {shlex.quote(OVERVIEW_SCAN)}'
    d = shlex.quote(out)
    view2 = os.path.join(out, 'view2')
    # 분석은 ROS 없이 이 PC 에서 (Ollama). 두 번째 자리를 찍으면 두 자리를 함께 다시 분석한다
    analyze = [sys.executable, OVERVIEW_SCAN, 'analyze', '--dir', out,
               '--model', os.environ.get('VLM_MODEL') or 'qwen3.5:4b']
    if os.environ.get('SCAN_TAG_SIZE'):
        analyze += ['--tag-size', os.environ['SCAN_TAG_SIZE']]
    if os.environ.get('SCAN_NO_VLM') == '1':
        # 수거함 태그만 (물품은 미션 Search 가 탐지기 + 물체 지도로 찾는다). Ollama 불필요
        analyze += ['--no-vlm']
    tag_stop = ' --stop-after-tags' if os.environ.get('SCAN_NO_VLM') == '1' else ''

    def step(name, command=None, nav=False):
        """한 단계 실행 (command 가 없으면 분석). nav=True 면 Nav2 도메인, 아니면 로봇 도메인."""
        print(f'— {name}', flush=True)
        if command is None:
            return subprocess.call(analyze)
        return ros(container, domain, command, nav=nav)

    def failed(name, rc):
        print(f'전체 스캔: {name} 단계 실패 (코드 {rc}). 결과 폴더 {out}')
        return rc

    for name, command, nav in (('위치', f'{scan} pose --dir {d}', True),
                               ('촬영', f'{scan} capture --dir {d}{tag_stop}', False),
                               ('분석', None, False)):
        rc = step(name, command, nav)
        if rc != 0:
            return failed(name, rc)
    if second:
        rc = step('두 번째 자리', f'{scan} vantage --dir {d}', True)
        if rc == 0:
            with open(os.path.join(view2, 'vantage.json')) as f:
                angles = ','.join(str(a) for a in json.load(f)['angles'])
            rc = step('두 번째 촬영', f'{scan} capture --dir {shlex.quote(view2)} --angles={angles}{tag_stop}')
            if rc != 0:
                return failed('두 번째 촬영', rc)
            rc = step('다시 분석 (두 자리 함께)')
            if rc != 0:
                return failed('다시 분석', rc)
        elif rc != 10:          # 10 = 수거함을 다 찾아 생략
            print(f'두 번째 자리 실패 (코드 {rc}) → 시작 자리 결과로 경로만 계산 '
                  '(이동하다 멈췄으면 로봇이 시작 자리에 없으니 경로 시작점이 틀림)')
    # 경로는 미리 보기 지도(map.png)용이다. 미션은 따로 Nav2 로 계획하므로 못 그려도 스캔은 성공으로 친다
    # (12-05: 수거함 앞 자세가 지도 팽창 영역 안이라 "Start occupied" 로 3 구간 실패 → go 가 통째로 멈춤)
    rc = step('경로', f'{scan} paths --dir {d}', True)
    if rc != 0:
        print(f'경로 미리 보기 일부 실패 (코드 {rc}) — 수거함·물품 좌표는 그대로 씀 (미션이 따로 계획)')
    print(f'전체 스캔 끝: {out}/map.png (지도), contact.jpg (사진)')
    return 0


def main():
    global T_INPUT
    T_INPUT = time.time()
    ap = argparse.ArgumentParser()
    ap.add_argument('text')
    ap.add_argument('-y', '--yes', action='store_true', help='움직이는 동작도 확인 없이 실행')
    ap.add_argument('--dry-run', action='store_true', help='해석만 하고 실행하지 않음')
    args = ap.parse_args()
    url = os.environ.get('OLLAMA_URL', 'http://localhost:11434')
    model = os.environ.get('SAY_MODEL') or os.environ.get('VLM_MODEL') or 'qwen3-vl:4b-instruct'
    container = os.environ.get('ROS_CONTAINER', 'isaacRosDocker')
    domain = os.environ.get('SIM_DOMAIN_ID', '99')
    ctx = (container, domain)

    # 멈춤·위험은 VLM 해석을 기다리지 않는다 (해석이 수 초 걸리고, Ollama 가 죽어 있어도 멈춰야 함)
    t = args.text.lower().replace(' ', '')
    if any(w in t for w in ESTOP_WORDS):
        print('위험 말 → E-stop (VLM 거치지 않음)')
        rc = ros(container, domain, "ros2 topic pub --once -w 1 /safety/estop std_msgs/msg/Bool '{data: true}'"
                 " && echo 'E-stop 걸림. 해제는 사람이: ros2 service call /safety/reset std_srvs/srv/Trigger'")
        say_log({'text': args.text, 'model': '', 'decision': 'sent', 'action': 'estop', 'returncode': rc}, ctx)
        return rc
    if any(w in t for w in STOP_WORDS):
        print('멈춤 말 → 미션 정지 (VLM 거치지 않음)')
        rc = ros(container, domain, MISSION_STOP)
        say_log({'text': args.text, 'model': '', 'decision': 'sent', 'action': 'mission_stop', 'returncode': rc}, ctx)
        return rc

    if any(w in t for w in SCAN_WORDS):
        print('전체 스캔 말 → 해석 없이 바로 (제자리에서 팔만 움직임)')
        if args.dry_run:
            return 0
        return run_scan(args, {'text': args.text, 'model': '', 'action': 'scan'}, ctx)

    if any(w in t for w in SCENE_WORDS) and not any(w in t for w in ACTION_WORDS):
        print('카메라 장면 질문 → VLM 에 바로 물음 (5~20 초)', flush=True)
        return 0 if args.dry_run else subprocess.call([os.path.join(HERE, 'ask_vlm.sh'), args.text])

    pl = places()
    print(f'명령 해석 중 ({model})...', flush=True)
    log = {'text': args.text, 'model': model, 'raw_output': '', 'parsed': None, 'latency_s': None, 'decision': ''}
    try:
        cmd, dt, raw = interpret(args.text, url, model, list(pl), with_raw=True)
    except urllib.error.HTTPError as e:  # 404 = 모델 없음 (SAY_MODEL 을 pull 안 함)
        hint = f" — 'ollama pull {model}' 또는 sim/sim.env 의 SAY_MODEL 비우기" if e.code == 404 else ''
        print(f'명령 해석 실패: Ollama {e.code} ({model}){hint}. 아무것도 실행하지 않았습니다.')
        say_log(dict(log, decision=f'error: Ollama {e.code}'), ctx)
        return 4
    except (urllib.error.URLError, TimeoutError, OSError, KeyError, ValueError) as e:
        print(f'명령 해석 실패: {type(e).__name__}: {e} (Ollama {url} 가 떠 있는지 확인). 아무것도 실행하지 않았습니다.')
        say_log(dict(log, decision=f'error: {type(e).__name__}: {e}'), ctx)
        return 4
    log.update(raw_output=raw, parsed=cmd, latency_s=round(dt, 3))
    print(f'해석 ({model}, {dt:.1f} s): {json.dumps(cmd, ensure_ascii=False)}')
    action = cmd['action']
    # 검증: 확실하지 않거나 문장에 근거가 없으면 움직이지 않고 다시 묻는다
    if action == 'none' or not cmd.get('clear', False):
        print('다시 말씀해 주세요: ' + (cmd.get('reask') or '무엇을 할지 알아듣지 못했습니다. '
              '예) "우유팩 수거해줘", "구역 2 캔 치워줘", "구역 1로 가"'))
        say_log(dict(log, decision='reask (불명확)'), ctx)
        return 3
    ok, reask = grounded(cmd, args.text)
    if not ok:
        print('다시 말씀해 주세요: ' + reask)
        say_log(dict(log, decision='reask (문장 근거 없음): ' + reask), ctx)
        return 3
    if args.dry_run:
        say_log(dict(log, decision='dry_run'), ctx)
        return 0

    if action == 'estop':  # 멈추는 쪽은 확인 없이 바로. 보낸 뒤에 'sent' 로 기록
        rc = ros(container, domain, "ros2 topic pub --once /safety/estop std_msgs/msg/Bool '{data: true}'"
                 " && echo 'E-stop 걸림. 해제는 사람이: ros2 service call /safety/reset std_srvs/srv/Trigger'")
        say_log(dict(log, decision='sent', returncode=rc), ctx)
        return rc
    if action == 'mission_stop':
        rc = ros(container, domain, MISSION_STOP)
        say_log(dict(log, decision='sent', returncode=rc), ctx)
        return rc
    if action == 'ask':
        say_log(dict(log, decision='started (ask_vlm.sh)'), ctx)
        return subprocess.call([os.path.join(HERE, 'ask_vlm.sh'), cmd['question'] or args.text])
    if action == 'scan':
        return run_scan(args, log, ctx)

    if action == 'go':
        x, y, yaw = pl[cmd['place']]
        what = f"Nav2 로 {cmd['place']} ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°) 이동"
        if os.environ.get('SAY_FRAME') == 'real':
            what += f" [실물 지도, REAL_FLIP={os.environ.get('REAL_FLIP', '0')}]"
    elif action == 'collect':
        classes = sorted(set(cmd['classes']))
        stations = sorted(set(cmd.get('stations') or []))
        where = ', '.join(stations) if stations else '모든 구역 (가까운 곳부터)'
        what = (f"{', '.join(classes)} 만 수거 @ {where} — 하나씩: 집으면 바로 해당 수거함에 놓고 다음 구역. "
                "다른 종류는 건드리지 않음. 실행 중이면 지금 작업 뒤 대기열")
    else:
        what = '전부 수거 미션 시작 (받침대 → VLM 판단 → 파지 → 수거함, 자동)'
    if not args.yes:
        try:
            if input(f'{what} — 실행할까요? [y/N] ').strip().lower() not in ('y', 'yes', 'ㅛ'):
                print('취소')
                say_log(dict(log, decision='cancelled'), ctx)
                return 1
        except EOFError:
            print('확인 입력이 없어 취소 (-y 로 생략 가능)')
            say_log(dict(log, decision='cancelled'), ctx)
            return 1
    if action in ('mission_start', 'collect'):
        # 전부 수거도 /mission/collect (종류·구역 비움 = /mission/start 와 같음) 로 보내 원문·원출력을 회차에 남긴다
        req = (collect_request(classes, stations, args.text, raw) if action == 'collect'
               else collect_request([], [], args.text, raw))
        out = []
        rc = ros(container, domain, 'ros2 service call /mission/collect recycle_interfaces/srv/Collect ' +
                 shlex.quote(json.dumps(req, ensure_ascii=False)), capture=out)
        # 바로 시작했으면 그 회차 폴더에, 대기열·거부면 no_run 에 (대기 작업의 회차는 /mission/instruction 의 원문으로 대조)
        say_log(dict(log, decision='sent', service='/mission/collect', request=req, returncode=rc), ctx,
                parse_run_id(''.join(out)))
        return rc
    say_log(dict(log, decision='started (navigate_to_pose)'), ctx)
    goal = ('{pose: {header: {frame_id: map}, pose: {position: {x: %.4f, y: %.4f}, '
            'orientation: {z: %.6f, w: %.6f}}}}' % (x, y, math.sin(yaw / 2), math.cos(yaw / 2)))
    return ros(container, domain, f"ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{goal}'",
               interactive=True, nav=True)


if __name__ == '__main__':
    sys.exit(main())
