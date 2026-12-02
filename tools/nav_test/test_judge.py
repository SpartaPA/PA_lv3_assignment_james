"""judge.py 검사 — 합성 시계열 (ROS 불필요).

  python3 -m pytest -q tools/nav_test

장면: map x 축 직선 통로 (0,0) → (4,0).
  A detour      : 0.2 m 상자 중심 (2,0) 을 출발 전에 놓음. 로봇은 x=1.0 에서 y=0.6 으로 비켜 지나간다.
  B stop_resume : 두께 0.05 m · 길이 0.8 m 판을 (2,0) 에 밀어 막음 → 로봇 x=1.4 에서 정지 → 판을 -y 로 0.8 m 당김 →
                  y=0.4 로 지나간다.
스캔은 로봇 위치에서 실제 장애물(당긴 뒤에는 옮긴 판)로 레이를 쏴 만든다.
"""
import json
import math
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import judge  # noqa: E402

T0 = 1000.0
DT = 0.1
BOX = [(1.9, -0.1), (2.1, -0.1), (2.1, 0.1), (1.9, 0.1)]
BOARD = [(1.975, -0.4), (2.025, -0.4), (2.025, 0.4), (1.975, 0.4)]
BOARD_PULLED = [(x, y - 0.8) for x, y in BOARD]


def cfg(case='detour', **over):
    with open(os.path.join(HERE, 'nav_obstacle.yaml'), encoding='utf-8') as f:
        c = yaml.safe_load(f)
    c['case'] = case
    c['start_pose'] = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    c['goal_pose'] = {'x': 4.0, 'y': 0.0, 'yaw': 0.0}
    if case == 'detour':
        c['obstacle'].update(center={'x': 2.0, 'y': 0.0}, shape='box', size_x=0.2, size_y=0.2, yaw=0.0)
    else:
        c['obstacle'].update(center={'x': 2.0, 'y': 0.0}, shape='box', size_x=0.05, size_y=0.8, yaw=0.0)
    c.update(over)
    return c


# ───────────────────────────── 합성 데이터
def raycast(origin, ang, polys, rmax=3.5):
    best = math.inf
    ox, oy = origin
    dx, dy = math.cos(ang), math.sin(ang)
    for poly in polys:
        for (x1, y1), (x2, y2) in judge._edges(poly):
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
            u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
    return best if best <= rmax else None


def scan_rec(t, pose, polys, n=90):
    """n 빔 (기본 4° — 시험 속도용. 실물 LDS 는 1°)."""
    lp = judge.compose(pose, judge.lidar_of(cfg()))
    r = [raycast(lp[:2], lp[2] - math.pi + i * 2 * math.pi / n, polys) for i in range(n)]
    return {'t': t, 'k': 'scan', 'amin': -math.pi, 'ainc': 2 * math.pi / n, 'rmin': 0.12, 'rmax': 3.5,
            'r': [None if v is None else round(v, 3) for v in r]}


def simulate(segments, t_start, obstacles_at):
    """segments: ('move', [(x,y)...], v) | ('wait', s). 반환: 레코드, 끝 시각."""
    recs, t = [], t_start
    pose = None
    cache = {}

    def emit(x, y, yaw, v):
        nonlocal t
        recs.append({'t': t, 'k': 'odom', 'x': x, 'y': y, 'yaw': yaw, 'vx': v, 'wz': 0.0})
        recs.append({'t': t + 0.01, 'k': 'amcl', 'x': x, 'y': y, 'yaw': yaw, 'sx': 0.05, 'sy': 0.05,
                     'syaw': 0.05, 'stamp': t})
        recs.append({'t': t + 0.02, 'k': 'cmd', 'topic': '/cmd_vel', 'vx': v, 'wz': 0.0})
        obs = obstacles_at(t)
        key = (x, y, yaw, tuple(map(id, obs)))
        if key not in cache:                     # 제자리 대기 중에는 같은 스캔 (시험 속도)
            cache[key] = scan_rec(0.0, (x, y, yaw), obs)
        recs.append(dict(cache[key], t=t + 0.03))
        t += DT

    for seg in segments:
        if seg[0] == 'move':
            pts, v = seg[1], seg[2]
            for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
                L = math.hypot(x2 - x1, y2 - y1)
                yaw = math.atan2(y2 - y1, x2 - x1)
                n = max(1, int(round(L / v / DT)))
                for i in range(n):
                    u = i / n
                    emit(x1 + u * (x2 - x1), y1 + u * (y2 - y1), yaw, v)
                pose = (x2, y2, yaw)
        else:
            for _ in range(int(round(seg[1] / DT))):
                emit(pose[0], pose[1], pose[2], 0.0)
    return recs, t


def plans_every_second(t_from, t_to, choose):
    out, tp = [], t_from
    while tp < t_to:
        out.append({'t': tp, 'k': 'plan', 'pts': choose(tp)})
        tp += 1.0
    return out


STRAIGHT = [[x / 10, 0.0] for x in range(0, 41)]


def run_detour(replan=True, detour_y=0.6, arrive=True):
    wp = [(1.0, 0.0), (1.4, detour_y), (2.6, detour_y), (3.0, 0.0), (4.0, 0.0)]
    recs = [{'t': T0 - 5.0, 'k': 'event', 'name': 'obstacle_placed'},
            {'t': T0, 'k': 'event', 'name': 'goal_sent'}]
    segs = [('move', [(0.0, 0.0), (1.0, 0.0)], 0.15)]
    segs += [('move', wp, 0.15), ('wait', 0.3)] if arrive else [('wait', 185.0)]
    body, t_end = simulate(segs, T0 + 0.1, lambda t: [BOX])
    recs += body
    recs += plans_every_second(T0 + 0.05, t_end, lambda tp: [list(p) for p in wp] if replan and tp >= T0 + 3
                               else STRAIGHT)
    if arrive:
        recs.append({'t': t_end, 'k': 'event', 'name': 'goal_result', 'status': judge.SUCCEEDED})
    else:
        recs.append({'t': T0 + 180.0, 'k': 'event', 'name': 'timeout'})
        recs.append({'t': T0 + 180.5, 'k': 'event', 'name': 'goal_result', 'status': 5})
    recs.append({'t': t_end + 0.1, 'k': 'event', 'name': 'run_end'})
    return recs


def run_stop_resume(stop=True, resume=True):
    t_obs, t_stop_at = T0 + 1.0, None
    wp = [(1.4, 0.0), (1.7, 0.4), (2.4, 0.4), (2.8, 0.0), (4.0, 0.0)]
    segs = [('move', [(0.0, 0.0), (1.4, 0.0)], 0.15)]
    if stop:
        segs.append(('wait', 3.0))
    else:   # 느리게 계속 (정지 아님) — 판이 이미 당겨진 뒤 지나감
        segs.append(('move', [(1.4, 0.0), (1.55, 0.0)], 0.05))
        wp[0] = (1.55, 0.0)
    segs += [('move', wp, 0.15), ('wait', 0.3)] if resume else [('wait', 175.0)]
    t_move_end = T0 + 0.1 + 1.4 / 0.15
    t_gap = t_move_end + 2.0

    def obstacles(t):
        if t < t_obs:
            return []
        return [BOARD] if t < t_gap else [BOARD_PULLED]

    recs = [{'t': T0, 'k': 'event', 'name': 'goal_sent'},
            {'t': t_obs, 'k': 'event', 'name': 'obstacle_placed'},
            {'t': t_gap, 'k': 'event', 'name': 'gap_opened'}]
    body, t_end = simulate(segs, T0 + 0.1, obstacles)
    recs += body
    recs += plans_every_second(T0 + 0.05, t_end, lambda tp: [list(p) for p in wp] if tp >= t_gap + 0.5
                               else STRAIGHT)
    if resume:
        recs.append({'t': t_end, 'k': 'event', 'name': 'goal_result', 'status': judge.SUCCEEDED})
    else:
        recs.append({'t': T0 + 180.0, 'k': 'event', 'name': 'timeout'})
    recs.append({'t': t_end + 0.1, 'k': 'event', 'name': 'run_end'})
    del t_stop_at
    return recs


# ───────────────────────────── A detour
def test_detour_clean_pass():
    r = judge.judge(run_detour(), cfg())
    assert r['label'] == 'pass', judge.format_result(r)
    ph = r['phases']
    assert ph['replan']['pass'] and ph['replan']['deviation_m'] >= 0.15
    assert ph['detour']['pass'] and ph['resume']['pass']
    assert ph['no_collision']['pass'] and 0.25 < ph['no_collision']['scan_min_m'] < 0.45
    assert ph['goal']['pass'] and ph['goal']['status'] == 'SUCCEEDED'
    assert not ph['stop']['required']          # A 는 정지를 요구하지 않음
    assert r['provisional'] and 'stop_zone' in r['tbd_thresholds_used']


def test_detour_no_replan():
    r = judge.judge(run_detour(replan=False), cfg())
    assert not r['phases']['replan']['pass']
    assert r['label'] == 'fail'


def test_detour_collision_distance_violation():
    # y=0.25 로 지나가면 footprint 오른쪽 (0.25-0.16=0.09) 이 상자 (y ≤ 0.1) 와 겹친다 → 스캔 거리 ≈ 0
    r = judge.judge(run_detour(detour_y=0.25), cfg())
    nc = r['phases']['no_collision']
    assert not nc['pass'] and nc['scan_min_m'] < 0.05
    assert r['label'] == 'fail'


def test_detour_timeout():
    r = judge.judge(run_detour(arrive=False), cfg())
    assert r['timed_out'] and 'timeout' in r['phases']['goal']['reason']
    assert not r['phases']['detour']['pass']
    assert r['label'] == 'fail'


# ───────────────────────────── B stop_resume
def test_stop_resume_clean_pass():
    r = judge.judge(run_stop_resume(), cfg('stop_resume'))
    assert r['label'] == 'pass', judge.format_result(r)
    st = r['phases']['stop']
    assert st['pass'] and st['source'] == 'odom' and st['duration_s'] >= 0.5
    assert 0.40 < st['scan_distance_m'] < 0.50          # footprint 앞 1.525 ↔ 판 1.975
    assert r['phases']['replan']['t'] > r['t_gap']
    assert r['phases']['resume']['t'] > r['t_gap'] and r['order_ok']
    assert r['phases']['no_collision']['pass']


def test_stop_resume_no_stop():
    r = judge.judge(run_stop_resume(stop=False), cfg('stop_resume'))
    assert not r['phases']['stop']['pass']
    assert r['label'] == 'fail'


def test_stop_resume_timeout_is_stop_only():
    r = judge.judge(run_stop_resume(resume=False), cfg('stop_resume'))
    assert r['timed_out'] and r['phases']['stop']['pass'] and not r['phases']['resume']['pass']
    assert r['label'] == 'stop_only'            # 정지만 부분 인정, 우회·재개 성공 아님


def test_stop_counts_only_near_obstacle():
    c = cfg('stop_resume')
    c['thresholds']['stop_zone'] = {'value': 0.3}
    r = judge.judge(run_stop_resume(), c)
    assert not r['phases']['stop']['pass'] and 'stop_zone' in r['phases']['stop']['reason']


def test_stop_needs_angular_still():
    recs = run_stop_resume()
    for x in recs:                               # 정지 중에도 제자리 회전 → 정지 아님
        if x['k'] == 'odom' and x['vx'] == 0.0:
            x['wz'] = 0.3
    r = judge.judge(recs, cfg('stop_resume'))
    assert not r['phases']['stop']['pass']


def test_missing_intervention_timestamp_fails():
    recs = [x for x in run_stop_resume() if x.get('name') != 'obstacle_placed']
    r = judge.judge(recs, cfg('stop_resume'))
    assert r['label'] == 'fail' and 'obstacle_placed' in r['phases']['stop']['reason']


def test_tbd_without_proposed_rejected():
    c = cfg()
    c['thresholds']['stop_zone'] = {'value': 'TBD'}
    with pytest.raises(ValueError):
        judge.judge(run_detour(), c)


# ───────────────────────────── 기하
def test_geometry_and_scan_clearance():
    fp = [(-0.2, -0.1), (0.1, -0.1), (0.1, 0.1), (-0.2, 0.1)]
    box = judge.obstacle_shape({'shape': 'box', 'center': {'x': 1.0, 'y': 0.0}, 'size_x': 0.2, 'size_y': 0.2})
    assert judge.clearance(judge.transform(fp, (0, 0, 0)), box) == pytest.approx(0.8)
    assert judge.clearance(judge.transform(fp, (0.85, 0, 0)), box) == 0.0
    s = scan_rec(0.0, (0.0, 0.0, 0.0), [box[1]], n=360)
    d = judge.scan_clearance(s, (0.0, 0.0, 0.0), fp, box, judge.lidar_of(cfg()), 0.3)
    assert d == pytest.approx(0.8, abs=0.01)
    # 장애물 예상 위치에서 먼 점(벽)은 무시
    wall = [(0.0, 0.5), (3.0, 0.5), (3.0, 0.6), (0.0, 0.6)]
    s = scan_rec(0.0, (0.0, 0.0, 0.0), [box[1], wall], n=360)
    assert judge.scan_clearance(s, (0.0, 0.0, 0.0), fp, box, judge.lidar_of(cfg()), 0.3) == pytest.approx(0.8, abs=0.01)
    tr = judge.PoseTrack([{'t': 0, 'x': 1.5, 'y': 0, 'yaw': 0}],
                         [{'t': 0, 'x': 1.0, 'y': 0, 'yaw': 0}, {'t': 1, 'x': 1.2, 'y': 0, 'yaw': 0}])
    assert tr.pose(1.0)[0] == pytest.approx(1.7)
    path = [(0, 0), (1, 0), (1, 1)]
    assert judge.arclength_of((1.2, 0.5), path) == pytest.approx(1.5)


# ───────────────────────────── 사람 체크리스트 · 회차 폴더 · 그림
def _run_yaml(case, res_cfg, checklist=None, video=''):
    cl = judge.checklist_template(case)
    for k, v in (checklist or {}).items():
        cl[k].update(v)
    return {'run_id': 'x', 'config': res_cfg, 'checklist': cl, 'video': video}


def test_finalize_needs_checklist_and_video():
    c = cfg()
    res = judge.judge(run_detour(), c)
    with pytest.raises(ValueError, match='미기입'):
        judge.finalize(_run_yaml('detour', c), res)
    all_ok = {k: {'ok': True, 'video_tc': '00:12'} for k in ('replan', 'detour', 'resume', 'no_contact', 'arrival')}
    with pytest.raises(ValueError, match='video'):
        judge.finalize(_run_yaml('detour', c, all_ok), res)
    out = judge.finalize(_run_yaml('detour', c, all_ok, video='videos/obs1.mp4'), res)
    assert out['label'] == 'pass' and out['auto_disagreements'] == []
    # 사람이 접촉을 봤다 → 사람 판정이 우선, 자동과 불일치 표시
    seen = dict(all_ok, no_contact={'ok': False})
    out = judge.finalize(_run_yaml('detour', c, seen, video='v.mp4'), res)
    assert out['label'] == 'fail' and out['auto_disagreements'] == ['no_contact']


def test_finalize_stop_only_and_missing_timecode():
    c = cfg('stop_resume')
    res = judge.judge(run_stop_resume(resume=False), c)
    cl = {'stop': {'ok': True, 'video_tc': '00:05'}, 'no_contact': {'ok': True, 'video_tc': '00:05'},
          'replan': {'ok': False}, 'resume': {'ok': False}, 'arrival': {'ok': False}}
    assert judge.finalize(_run_yaml('stop_resume', c, cl, video='v.mp4'), res)['label'] == 'stop_only'
    cl['stop'] = {'ok': True, 'video_tc': ''}
    with pytest.raises(ValueError, match='video_tc'):
        judge.finalize(_run_yaml('stop_resume', c, cl, video='v.mp4'), res)


def _write_map(tmp_path):
    w, h = 40, 20
    (tmp_path / 'arena.pgm').write_bytes(b'P5\n%d %d\n255\n' % (w, h) + bytes([254] * (w * h)))
    (tmp_path / 'arena.yaml').write_text('image: arena.pgm\nresolution: 0.125\norigin: [-0.5, -1.25, 0.0]\n')
    return str(tmp_path / 'arena.yaml')


def test_run_folder_roundtrip_and_plot(tmp_path):
    pytest.importorskip('matplotlib')
    c = cfg('stop_resume')
    c['map'] = {'yaml_path': _write_map(tmp_path), 'source': 'slam'}
    with open(tmp_path / 'run.yaml', 'w', encoding='utf-8') as f:
        yaml.safe_dump(_run_yaml('stop_resume', c), f, allow_unicode=True)
    with open(tmp_path / 'timeseries.jsonl', 'w', encoding='utf-8') as f:
        for x in run_stop_resume():
            f.write(json.dumps(x) + '\n')
    assert judge.main(['--run', str(tmp_path), '--write', '--plot']) == 0
    assert json.loads((tmp_path / 'judge.json').read_text())['label'] == 'pass'
    png = tmp_path / 'nav_obstacle.png'
    assert png.stat().st_size > 10_000 and png.read_bytes()[:4] == b'\x89PNG'
    # 체크리스트 미기입이면 확정 거부
    assert judge.main(['--run', str(tmp_path), '--finalize']) == 2
