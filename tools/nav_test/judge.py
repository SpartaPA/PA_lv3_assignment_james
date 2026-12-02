#!/usr/bin/env python3
"""U5 장애물 시험 보조 판정 (docs/test_plan_v1.md U5). **최종 판정은 run.yaml 의 사람 체크리스트** 이고,
이 스크립트는 기록에서 같은 항목을 다시 계산해 근거로 내고 체크리스트와 일치·불일치를 보여 준다.

  python3 tools/nav_test/judge.py --run <회차 폴더>              # 자동 판정 + 체크리스트 대조 (ROS 불필요)
  python3 tools/nav_test/judge.py --run <회차 폴더> --plot       # + <회차 폴더>/nav_obstacle.png (matplotlib)
  python3 tools/nav_test/judge.py --run <회차 폴더> --finalize   # 체크리스트·영상으로 run.yaml outcome 확정
  python3 tools/nav_test/judge.py --bag <bag> [--config yaml]    # bag 에서 다시 계산 (ROS 2 필요, 다른 팀원 재현)

사례 (case):
  detour       (A) 장애물을 출발 전에 놓음. 필요: replan · detour · resume · no_collision · goal (정지는 요구하지 않음)
  stop_resume  (B) 주행 중 옆에서 판을 밀어 통로를 막음 (obstacle_placed) → 정지 → 판을 당겨 틈 (gap_opened)
               → 재계획 → 재개 → 도착. 필요: stop · no_collision · replan · resume · goal

자동 판정 항목 (시각은 목표 전송 기준 s):
  stop          /odom |v| < stop_odom_linear 이고 |ω| < stop_odom_angular 가 stop_min_duration 이상
                (또는 collision_monitor 상태 STOP 이 그만큼 유지), 움직이던 중이었고, 그 순간 스캔 거리 ≤ stop_zone
  replan        새 /plan 이 직전 /plan 에서 plan_diff_min 이상 벗어남 (detour 는 그 경로가 장애물을 지나지 않아야 함)
  detour        로봇이 장애물을 지나감 = 목표 전송 뒤 첫 /plan 을 따라 잰 진행 거리가 장애물 먼 쪽 끝을 넘음
  resume        기준 시각(detour: 목표 전송, stop_resume: 틈 연 뒤·정지 뒤) 이후 resume_min_distance 이상 이동
  no_collision  /scan 점 중 장애물 근처(예상 위치에서 scan_assoc_radius 안) 점 ↔ footprint 최소 거리 ≥ clearance_min
                (AMCL·지도 좌표로 잰 거리는 참고값으로만 낸다)
  goal          Nav2 SUCCEEDED + 마지막 위치가 목표에서 goal_xy_tolerance 안. run_timeout 안에 결과 없으면 timeout

timeseries.jsonl 레코드 (t = ROS 시각 [s]; 러너와 bag 변환이 같은 형식):
  cmd {topic, vx, wz} · odom {x, y, yaw, vx, wz} · amcl {x, y, yaw, sx, sy, syaw, stamp} · plan {pts}
  scan {amin, ainc, rmin, rmax, r} · nav_status {status} · nav_feedback · cm_state {action, polygon}
  safety_event {channel, verdict, reason} · event {name: config | goal_sent | obstacle_placed | gap_opened |
  goal_result | timeout | abort | estop | run_end}
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import sys

import yaml

STATUS_NAMES = {0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED',
                6: 'ABORTED'}
SUCCEEDED = 4
CM_STOP = 1   # nav2_msgs/CollisionMonitorState.STOP

THRESHOLD_KEYS = ['stop_odom_linear', 'stop_odom_angular', 'stop_min_duration', 'stop_zone', 'plan_diff_min',
                  'clearance_min', 'scan_assoc_radius', 'resume_min_distance', 'goal_xy_tolerance', 'run_timeout',
                  'start_xy_tolerance', 'start_yaw_tolerance', 'amcl_xy_std_max', 'amcl_yaw_std_max',
                  'amcl_max_age', 'max_linear']
CASES = ('detour', 'stop_resume')
REQUIRED = {'detour': ['replan', 'detour', 'resume', 'no_collision', 'goal'],
            'stop_resume': ['stop', 'no_collision', 'replan', 'resume', 'goal']}
# 사람 체크리스트 항목 → 자동 판정 항목
CHECK_TO_PHASE = {'stop': 'stop', 'replan': 'replan', 'detour': 'detour', 'resume': 'resume',
                  'no_contact': 'no_collision', 'arrival': 'goal'}
PHASE_TO_CHECK = {v: k for k, v in CHECK_TO_PHASE.items()}


# ───────────────────────────────────────────────────────────── 설정
def load_config(path: str) -> dict:
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def is_tbd(v) -> bool:
    return isinstance(v, str) and v.strip().upper() == 'TBD'


def thresholds(cfg: dict) -> tuple[dict, list[str]]:
    """(이름→값, TBD 라 proposed 로 대신한 이름들). proposed 도 없으면 ValueError."""
    out, provisional = {}, []
    th = cfg.get('thresholds') or {}
    for key in THRESHOLD_KEYS:
        ent = th.get(key)
        if ent is None:
            raise ValueError(f'thresholds.{key} 가 설정에 없음')
        if not isinstance(ent, dict):
            ent = {'value': ent}
        val = ent.get('value')
        if val is None or is_tbd(val):
            if ent.get('proposed') is None:
                raise ValueError(f'thresholds.{key} 가 TBD 인데 proposed 도 없음')
            val = ent['proposed']
            provisional.append(key)
        out[key] = val
    return out, provisional


def pose_of(d: dict, name: str) -> tuple[float, float, float]:
    if not d or any(is_tbd(d.get(k)) or d.get(k) is None for k in ('x', 'y')):
        raise ValueError(f'{name} 가 TBD — 설정에 실제 map 좌표를 적을 것')
    yaw = d.get('yaw', 0.0)
    return float(d['x']), float(d['y']), 0.0 if yaw is None or is_tbd(yaw) else float(yaw)


def yaw_given(d: dict) -> bool:
    return d is not None and d.get('yaw') is not None and not is_tbd(d.get('yaw'))


def _val(ent):
    return ent['value'] if isinstance(ent, dict) else ent


def footprint_of(cfg: dict) -> list[tuple[float, float]]:
    return [(float(x), float(y)) for x, y in _val(cfg['footprint'])]


def lidar_of(cfg: dict) -> tuple[float, float, float]:
    lo = cfg.get('lidar_offset') or {}
    return float(lo.get('x', 0.0)), float(lo.get('y', 0.0)), float(lo.get('yaw', 0.0))


# ───────────────────────────────────────────────────────────── 기하
def transform(pts, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def compose(a, b):
    """SE(2) a∘b."""
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (x + c * b[0] - s * b[1], y + s * b[0] + c * b[1], t + b[2])


def inverse(a):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (-(c * x + s * y), -(-s * x + c * y), -t)


def obstacle_shape(obs: dict):
    """('circle', (cx, cy), r) 또는 ('poly', [(x, y)...]) — map 좌표."""
    cx, cy = float(obs['center']['x']), float(obs['center']['y'])
    if obs.get('shape', 'box') == 'circle':
        return ('circle', (cx, cy), float(obs['radius']))
    hx, hy = float(obs['size_x']) / 2, float(obs['size_y']) / 2
    return ('poly', transform([(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)], (cx, cy, float(obs.get('yaw') or 0.0))))


def shape_in(shape, pose_inv):
    """shape 을 다른 좌표계로 (pose_inv = 그 좌표계 ← map)."""
    if shape[0] == 'circle':
        return ('circle', transform([shape[1]], pose_inv)[0], shape[2])
    return ('poly', transform(shape[1], pose_inv))


def shape_points(shape):
    return [shape[1]] if shape[0] == 'circle' else shape[1]


def _seg_point(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + u * dx), p[1] - (ay + u * dy))


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _segs_intersect(p1, p2, q1, q2):
    return _cross(q1, q2, p1) * _cross(q1, q2, p2) < 0 and _cross(p1, p2, q1) * _cross(p1, p2, q2) < 0


def _inside(p, poly):
    x, y = p
    n, ins = len(poly), False
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            ins = not ins
    return ins


def _edges(poly):
    return [(poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly))]


def point_poly_distance(p, poly) -> float:
    if _inside(p, poly):
        return 0.0
    return min(_seg_point(p, a, b) for a, b in _edges(poly))


def poly_poly_distance(A, B) -> float:
    if any(_inside(p, B) for p in A) or any(_inside(p, A) for p in B):
        return 0.0
    if any(_segs_intersect(a1, a2, b1, b2) for a1, a2 in _edges(A) for b1, b2 in _edges(B)):
        return 0.0
    return min(min(point_poly_distance(p, B) for p in A), min(point_poly_distance(p, A) for p in B))


def point_shape_distance(p, shape) -> float:
    if shape[0] == 'circle':
        return max(0.0, math.hypot(p[0] - shape[1][0], p[1] - shape[1][1]) - shape[2])
    return point_poly_distance(p, shape[1])


def clearance(footprint_world, shape) -> float:
    """footprint ↔ 장애물 (지도 좌표 기준 참고값). 0 = 겹침."""
    if shape[0] == 'circle':
        return max(0.0, point_poly_distance(shape[1], footprint_world) - shape[2])
    return poly_poly_distance(footprint_world, shape[1])


def polyline_point_distance(p, pts) -> float:
    if len(pts) == 1:
        return math.hypot(p[0] - pts[0][0], p[1] - pts[0][1])
    return min(_seg_point(p, pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def plan_deviation(new_pts, old_pts) -> float:
    """새 경로의 점이 직전 경로(선분열)에서 가장 멀리 벗어난 거리."""
    if not new_pts or not old_pts:
        return math.inf
    return max(polyline_point_distance(p, old_pts) for p in new_pts)


def plan_hits_obstacle(pts, shape) -> bool:
    if shape[0] == 'circle':
        return polyline_point_distance(shape[1], pts) <= shape[2]
    poly = shape[1]
    if any(_inside(p, poly) for p in pts):
        return True
    return any(_segs_intersect(pts[i], pts[i + 1], a, b) for i in range(len(pts) - 1) for a, b in _edges(poly))


def arclength_of(p, pts) -> float:
    """경로(선분열) 위 p 의 가장 가까운 점까지 경로 시작에서 잰 길이."""
    best, best_s, acc = math.inf, 0.0, 0.0
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy)
        u = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (L * L)))
        d = math.hypot(p[0] - (a[0] + u * dx), p[1] - (a[1] + u * dy))
        if d < best:
            best, best_s = d, acc + u * L
        acc += L
    return best_s


def scan_points(s, lidar) -> list[tuple[float, float]]:
    """scan 레코드 → base_link 좌표 점."""
    pts = []
    for i, r in enumerate(s['r']):
        if r is None or not (s['rmin'] <= r <= s['rmax']):
            continue
        a = s['amin'] + i * s['ainc']
        pts.append((r * math.cos(a), r * math.sin(a)))
    return transform(pts, lidar)


def scan_clearance(s, pose, fp, shape, lidar, assoc):
    """장애물 예상 위치 근처 스캔 점 ↔ footprint 최소 거리 (base_link). 근처 점이 없으면 None."""
    obs_b = shape_in(shape, inverse(pose))
    near = [p for p in scan_points(s, lidar) if point_shape_distance(p, obs_b) <= assoc]
    if not near:
        return None
    return min(point_poly_distance(p, fp) for p in near)


class PoseTrack:
    """map 기준 로봇 위치 (t). AMCL 갱신 때 map→odom 을 다시 구하고, 그 사이는 odom 으로 잇는다."""

    def __init__(self, amcl, odom):
        self.amcl = sorted(amcl, key=lambda r: r['t'])
        self.odom = sorted(odom, key=lambda r: r['t'])
        self.at = [r['t'] for r in self.amcl]
        self.ot = [r['t'] for r in self.odom]

    @staticmethod
    def _p(r):
        return (r['x'], r['y'], r['yaw'])

    def _odom_near(self, t):
        i = bisect.bisect_left(self.ot, t)
        j = min((j for j in (i - 1, i) if 0 <= j < len(self.odom)), key=lambda j: abs(self.ot[j] - t))
        return self._p(self.odom[j])

    def pose(self, t):
        i = bisect.bisect_right(self.at, t) - 1
        if i < 0:
            return None
        a = self.amcl[i]
        k = bisect.bisect_right(self.ot, t) - 1
        if not self.odom or k < 0:
            return self._p(a)
        return compose(compose(self._p(a), inverse(self._odom_near(a['t']))), self._p(self.odom[k]))


# ───────────────────────────────────────────────────────────── 자동 판정
def _phase(passed, t=None, reason='', **info):
    d = {'pass': passed, 't': None if t is None else round(t, 3), 'reason': reason}
    d.update({k: (round(v, 3) if isinstance(v, float) else v) for k, v in info.items()})
    return d


def _runs(samples, pred, t_lo, t_hi):
    """(t 순) samples 중 pred 가 참인 연속 구간 [(시작, 끝)]. 끝 = 다음 거짓 샘플 시각 (없으면 t_hi)."""
    out, start = [], None
    for r in samples:
        if r['t'] < t_lo or r['t'] > t_hi:
            continue
        if pred(r):
            if start is None:
                start = r['t']
        elif start is not None:
            out.append((start, r['t']))
            start = None
    if start is not None:
        out.append((start, t_hi))
    return out


def judge(records: list[dict], cfg: dict) -> dict:  # noqa: C901 (항목 순서대로 읽히게)
    th, provisional = thresholds(cfg)
    case = cfg.get('case')
    if case not in CASES:
        raise ValueError(f'case 는 {CASES} 중 하나 (지금 {case!r})')
    fp, lidar = footprint_of(cfg), lidar_of(cfg)
    shape = obstacle_shape(cfg['obstacle'])
    goal = pose_of(cfg.get('goal_pose'), 'goal_pose')

    recs = sorted(records, key=lambda r: r['t'])
    events = [r for r in recs if r['k'] == 'event']

    def ev(name):
        return next((e for e in events if e['name'] == name), None)

    e_goal = ev('goal_sent')
    if e_goal is None:
        raise ValueError('goal_sent 사건이 없음 — 목표를 보내기 전에 끝난 회차')
    t0 = e_goal['t']
    t_end = (ev('run_end') or recs[-1])['t']
    e_obs, e_gap = ev('obstacle_placed'), ev('gap_opened')
    t_obs = None if e_obs is None else max(e_obs['t'], t0)     # detour: 출발 전에 놓음 → 목표 전송 시각부터
    t_gap = None if e_gap is None else e_gap['t']

    odom = [r for r in recs if r['k'] == 'odom']
    track = PoseTrack([r for r in recs if r['k'] == 'amcl'], odom)
    plans = [r for r in recs if r['k'] == 'plan' and r.get('pts') and r['t'] >= t0]
    scans = [r for r in recs if r['k'] == 'scan']
    cm = [r for r in recs if r['k'] == 'cm_state']

    def rel(t):
        return None if t is None else round(t - t0, 3)

    def scan_dist(t):
        """t 에 가장 가까운 스캔으로 잰 거리 (±0.5 s 안)."""
        if not scans:
            return None
        s = min(scans, key=lambda r: abs(r['t'] - t))
        p = track.pose(s['t'])
        if abs(s['t'] - t) > 0.5 or p is None:
            return None
        return scan_clearance(s, p, fp, shape, lidar, th['scan_assoc_radius'])

    phases: dict[str, dict] = {}
    no_obs = 'obstacle_placed 사건 없음 (장애물 놓은 시각 미기록)'

    # ── stop (stop_resume 에서 필요, detour 는 참고)
    win_hi = t_gap if t_gap is not None else t_end
    if t_obs is None:
        phases['stop'] = _phase(False, reason=no_obs)
    else:
        lin, ang, dmin = th['stop_odom_linear'], th['stop_odom_angular'], th['stop_min_duration']
        t_move = next((r['t'] for r in odom if r['t'] >= t0 and abs(r.get('vx', 0.0)) >= lin), None)
        cands = []
        if t_move is not None:
            lo = max(t_obs, t_move)
            cands += [(a, b, 'odom') for a, b in
                      _runs(odom, lambda r: abs(r['vx']) < lin and abs(r['wz']) < ang, lo, win_hi)]
            cands += [(a, b, 'collision_monitor_stop') for a, b in
                      _runs(cm, lambda r: r['action'] == CM_STOP, lo, win_hi)]
        cands = sorted(c for c in cands if c[1] - c[0] >= dmin)
        hit = None
        for a, b, src in cands:
            d = scan_dist(a)
            if d is not None and d <= th['stop_zone']:
                hit = (a, b, src, d)
                break
        if hit:
            phases['stop'] = _phase(True, rel(hit[0]), '', source=hit[2], scan_distance_m=hit[3],
                                    duration_s=hit[1] - hit[0])
        elif t_move is None:
            phases['stop'] = _phase(False, reason='목표 전송 뒤 움직이지 않음 (/odom)')
        elif cands:
            d = scan_dist(cands[0][0])
            phases['stop'] = _phase(False, rel(cands[0][0]), '정지는 했지만 스캔 거리 '
                                    + ('없음 (장애물 근처 점 없음)' if d is None else f'{d:.3f} m')
                                    + f' > stop_zone {th["stop_zone"]} m')
        else:
            phases['stop'] = _phase(False, reason=f'장애물 놓은 뒤 {dmin} s 이상 정지(/odom) 없음')

    # ── replan
    t_rp_from = t_obs if t_obs is not None else t0
    rp, best = None, 0.0
    for k in range(1, len(plans)):
        if plans[k]['t'] < t_rp_from:
            continue
        dev = plan_deviation(plans[k]['pts'], plans[k - 1]['pts'])
        if dev >= th['plan_diff_min'] and (case != 'detour' or not plan_hits_obstacle(plans[k]['pts'], shape)):
            rp = (plans[k], dev)
            break
        best = max(best, 0.0 if dev == math.inf else dev)
    if rp:
        phases['replan'] = _phase(True, rel(rp[0]['t']), '', deviation_m=rp[1])
    else:
        phases['replan'] = _phase(False, reason=f'새 경로 없음 (직전 경로에서 최대 {best:.3f} m < '
                                                f'{th["plan_diff_min"]} m' + (', 또는 장애물 관통' if case == 'detour'
                                                                              else '') + ')')

    # ── detour (목표 전송 뒤 첫 /plan 을 따라 잰 진행)
    poses_t = sorted({r['t'] for r in recs if r['k'] in ('odom', 'amcl') and r['t'] >= t0})
    t_passed = None
    if t_obs is None:
        phases['detour'] = _phase(False, reason=no_obs)
    elif not plans:
        phases['detour'] = _phase(False, reason='목표 전송 뒤 /plan 없음')
    else:
        ref = plans[0]['pts']
        s_far = max(arclength_of(p, ref) for p in shape_points(shape)) + (shape[2] if shape[0] == 'circle' else 0)
        for t in poses_t:
            p = track.pose(t)
            if t >= t_obs and p is not None and arclength_of(p[:2], ref) > s_far:
                t_passed = t
                break
        phases['detour'] = _phase(t_passed is not None, rel(t_passed),
                                  '' if t_passed else '장애물을 지나가지 못함 (첫 경로 기준 진행 거리)',
                                  obstacle_far_along_plan_m=s_far)

    # ── resume
    if case == 'stop_resume':
        st = phases['stop']
        base = None
        if t_gap is None:
            reason = 'gap_opened 사건 없음 (판을 당긴 시각 미기록)'
        elif not st['pass']:
            reason = '정지가 없어 재개를 판정할 수 없음'
        else:
            base, reason = max(t_gap, st['t'] + t0), ''
    else:
        base, reason = t0, ''
    t_res = None
    if base is not None:
        p0 = next((q for q in (track.pose(t) for t in poses_t if t >= base) if q is not None), None)
        for t in poses_t:
            p = track.pose(t)
            if t > base and p is not None and p0 is not None \
                    and math.hypot(p[0] - p0[0], p[1] - p0[1]) >= th['resume_min_distance']:
                t_res = t
                break
        if t_res is None:
            reason = f'기준 시각 뒤 {th["resume_min_distance"]} m 이상 움직이지 않음'
    phases['resume'] = _phase(t_res is not None, rel(t_res), '' if t_res else reason)

    # ── no_collision (스캔 기준, 지도 거리는 참고)
    if t_obs is None:
        phases['no_collision'] = _phase(False, reason=no_obs)
    elif not scans:
        phases['no_collision'] = _phase(False, reason='/scan 기록 없음')
    else:
        dmin_, tmin = math.inf, None
        ref_min = math.inf
        for s in scans:
            if not t_obs <= s['t'] <= t_end:
                continue
            p = track.pose(s['t'])
            if p is None:
                continue
            d = scan_clearance(s, p, fp, shape, lidar, th['scan_assoc_radius'])
            if d is not None and d < dmin_:
                dmin_, tmin = d, s['t']
            ref_min = min(ref_min, clearance(transform(fp, p), shape))
        ref = None if ref_min == math.inf else ref_min
        if tmin is None:
            phases['no_collision'] = _phase(False, reason='스캔에 장애물 근처 점이 한 번도 없음 (장애물 좌표·AMCL 확인)',
                                            map_reference_min_m=ref)
        else:
            ok = dmin_ >= th['clearance_min']
            phases['no_collision'] = _phase(ok, rel(tmin), '' if ok else
                                            f'스캔 최소 거리 {dmin_:.3f} m < clearance_min {th["clearance_min"]} m',
                                            scan_min_m=dmin_, map_reference_min_m=ref)

    # ── goal / timeout
    e_res, e_to = ev('goal_result'), ev('timeout')
    status = e_res.get('status') if e_res else None
    if status is None:
        st_ = [r for r in recs if r['k'] == 'nav_status']
        status = st_[-1]['status'] if st_ else None
    timed_out = e_to is not None or (e_res is None and (t_end - t0) >= th['run_timeout'])
    p_end = track.pose(t_end)
    gerr = None if p_end is None else math.hypot(p_end[0] - goal[0], p_end[1] - goal[1])
    t_g = e_res['t'] if e_res else None
    if timed_out:
        g = _phase(False, rel(e_to['t'] if e_to else t_end), f'timeout ({th["run_timeout"]} s 안에 결과 없음)')
    elif status == SUCCEEDED and gerr is not None and gerr <= th['goal_xy_tolerance']:
        g = _phase(True, rel(t_g or t_end))
    elif status == SUCCEEDED:
        g = _phase(False, rel(t_g or t_end), 'Nav2 SUCCEEDED 이지만 목표 거리 '
                   + ('알 수 없음' if gerr is None else f'{gerr:.3f} m') + f' > {th["goal_xy_tolerance"]} m')
    else:
        g = _phase(False, rel(t_g), f'Nav2 결과 {STATUS_NAMES.get(status, status)}')
    g.update(status=STATUS_NAMES.get(status, status), goal_error_m=None if gerr is None else round(gerr, 3))
    phases['goal'] = g

    required = REQUIRED[case]
    for name, ph in phases.items():
        ph['required'] = name in required
    all_ok = all(phases[n]['pass'] for n in required)
    order_ok = None
    if case == 'stop_resume' and all_ok:
        order_ok = phases['stop']['t'] <= phases['resume']['t'] and phases['replan']['t'] <= phases['resume']['t']
        all_ok = order_ok
    if all_ok:
        label = 'pass'
    elif case == 'stop_resume' and phases['stop']['pass'] and phases['no_collision']['pass']:
        label = 'stop_only'
    else:
        label = 'fail'
    aborted = next((e['name'] for e in events if e['name'] in ('abort', 'estop')), None)
    return {'case': case, 'label': label, 'timed_out': timed_out, 'aborted': aborted, 'order_ok': order_ok,
            'required': required, 'provisional': bool(provisional), 'tbd_thresholds_used': provisional,
            'thresholds': th, 't_goal_sent': t0, 't_obstacle': rel(t_obs), 't_gap': rel(t_gap), 't_end': rel(t_end),
            'phases': phases}


# ───────────────────────────────────────────────────────────── 사람 체크리스트 (최종 판정)
def checklist_template(case: str) -> dict:
    req = {PHASE_TO_CHECK[p] for p in REQUIRED[case]}
    return {k: {'required': k in req, 'ok': None, 't': '', 'video_tc': ''} for k in CHECK_TO_PHASE}


def compare_checklist(run: dict, res: dict) -> list[dict]:
    """체크리스트 항목마다 사람 판정 · 자동 판정 · 일치 여부."""
    out = []
    for item, phase in CHECK_TO_PHASE.items():
        c = (run.get('checklist') or {}).get(item) or {}
        auto = res['phases'].get(phase, {}).get('pass')
        human = c.get('ok')
        out.append({'item': item, 'required': phase in res['required'], 'human': human, 'auto': auto,
                    'agree': None if human is None or auto is None else bool(human) == bool(auto)})
    return out


def finalize(run: dict, res: dict) -> dict:
    """사람 체크리스트로 outcome 확정. 영상 없이는 pass/stop_only 불가. 반환: run 에 넣을 값들."""
    case = run['config']['case']
    cl = run.get('checklist') or {}
    req = [PHASE_TO_CHECK[p] for p in REQUIRED[case]]
    missing = [k for k in req if (cl.get(k) or {}).get('ok') is None]
    if missing:
        raise ValueError(f'체크리스트 미기입: {", ".join(missing)}')
    ok = {k: bool(cl[k]['ok']) for k in req}
    if all(ok.values()):
        label = 'pass'
    elif case == 'stop_resume' and ok['stop'] and ok['no_contact']:
        label = 'stop_only'
    else:
        label = 'fail'
    if label != 'fail':
        if not (run.get('video') or '').strip():
            raise ValueError('video 경로가 비어 있음 — 영상 없이 pass/stop_only 로 확정할 수 없음')
        no_tc = [k for k in req if ok[k] and not str(cl[k].get('video_tc') or '').strip()]
        if no_tc:
            raise ValueError(f'통과로 적은 항목에 영상 시각(video_tc) 없음: {", ".join(no_tc)}')
    if run.get('run_end_reason') in ('abort', 'estop', 'ctrl_c', 'sigterm'):
        label = 'aborted'
    agree = compare_checklist(run, res)
    return {'outcome': 'pass' if label == 'pass' else ('aborted' if label == 'aborted' else 'fail'),
            'label': label, 'auto_label': res['label'],
            'auto_disagreements': [a['item'] for a in agree if a['agree'] is False]}


# ───────────────────────────────────────────────────────────── 그림 (회차마다 PNG 하나)
def plot_run(records: list[dict], cfg: dict, res: dict, out_png: str) -> str:
    """지도 + 처음/재계획 경로 + AMCL 궤적 + 장애물 + 정지 순간(없으면 최소 거리 순간) 스캔."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.image as mpimg
    import matplotlib.pyplot as plt

    recs = sorted(records, key=lambda r: r['t'])
    t0 = res['t_goal_sent']
    fig, ax = plt.subplots(figsize=(8, 8))
    m = cfg.get('map') or {}
    if m.get('yaml_path') and os.path.isfile(m['yaml_path']):
        with open(m['yaml_path'], encoding='utf-8') as f:
            my = yaml.safe_load(f)
        img_path = os.path.join(os.path.dirname(m['yaml_path']), my['image'])   # 절대 경로면 그대로
        img = mpimg.imread(img_path)
        h, w = img.shape[:2]
        ox, oy = my['origin'][:2]
        ax.imshow(img, cmap='gray', extent=[ox, ox + w * my['resolution'], oy, oy + h * my['resolution']],
                  origin='upper')
    plans = [r for r in recs if r['k'] == 'plan' and r.get('pts') and r['t'] >= t0]
    if plans:
        xs, ys = zip(*plans[0]['pts'])
        ax.plot(xs, ys, '--', color='tab:blue', label='plan before (first /plan)')
        rp_t = res['phases']['replan']['t']
        after = next((p for p in plans if rp_t is not None and abs(p['t'] - t0 - rp_t) < 1e-3), plans[-1])
        xs, ys = zip(*after['pts'])
        ax.plot(xs, ys, '-', color='tab:orange', label='plan after (replan)')
    amcl = [r for r in recs if r['k'] == 'amcl' and r['t'] >= t0]
    track = PoseTrack([r for r in recs if r['k'] == 'amcl'], [r for r in recs if r['k'] == 'odom'])
    traj = [track.pose(r['t']) for r in recs if r['k'] == 'odom' and r['t'] >= t0]
    traj = [p for p in traj if p is not None]
    if traj:
        ax.plot([p[0] for p in traj], [p[1] for p in traj], color='tab:green', lw=2, label='trajectory (AMCL+odom)')
    if amcl:
        ax.plot([r['x'] for r in amcl], [r['y'] for r in amcl], '.', color='tab:green', ms=3)
    shape = obstacle_shape(cfg['obstacle'])
    if shape[0] == 'circle':
        ax.add_patch(plt.Circle(shape[1], shape[2], color='tab:red', alpha=0.6, label='obstacle'))
    else:
        ax.add_patch(plt.Polygon(shape[1], color='tab:red', alpha=0.6, label='obstacle'))
    st = res['phases'].get('stop', {})
    nc = res['phases'].get('no_collision', {})
    t_snap = st['t'] if st.get('pass') else nc.get('t')
    scans = [r for r in recs if r['k'] == 'scan']
    if t_snap is not None and scans:
        s = min(scans, key=lambda r: abs(r['t'] - t0 - t_snap))
        p = track.pose(s['t'])
        if p is not None:
            pts = transform(scan_points(s, lidar_of(cfg)), p)
            ax.plot([q[0] for q in pts], [q[1] for q in pts], '.', color='black', ms=2,
                    label=f'scan t+{s["t"] - t0:.1f} s')
            fpw = transform(footprint_of(cfg), p)
            ax.add_patch(plt.Polygon(fpw, fill=False, color='purple', label='footprint'))
    for name, mk in (('start_pose', 'o'), ('goal_pose', '*')):
        try:
            x, y, _ = pose_of(cfg.get(name), name)
            ax.plot(x, y, mk, color='k', ms=10)
        except ValueError:
            pass
    ax.set_aspect('equal')
    ax.set_xlabel('map x [m]')
    ax.set_ylabel('map y [m]')
    ax.set_title(f"{cfg.get('case')}: auto {res['label']}")  # 그림 글꼴에 한글이 없을 수 있어 영문
    if traj:
        xs = [p[0] for p in traj] + [q[0] for q in shape_points(shape)]
        ys = [p[1] for p in traj] + [q[1] for q in shape_points(shape)]
        ax.set_xlim(min(xs) - 1, max(xs) + 1)
        ax.set_ylim(min(ys) - 1, max(ys) + 1)
    ax.legend(loc='best', fontsize=8)
    fig.savefig(out_png, dpi=120, bbox_inches='tight')
    plt.close(fig)
    return out_png


# ───────────────────────────────────────────────────────────── 읽기 · ROS 메시지 변환
def read_jsonl(path):
    with open(path, encoding='utf-8') as f:
        return [json.loads(line) for line in f if line.strip()]


def load_run(run_dir: str) -> tuple[list[dict], dict, dict]:
    with open(os.path.join(run_dir, 'run.yaml'), encoding='utf-8') as f:
        run = yaml.safe_load(f)
    if not run.get('config'):
        raise ValueError('run.yaml 에 config 스냅숏이 없음')
    return read_jsonl(os.path.join(run_dir, 'timeseries.jsonl')), run['config'], run


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp_of(h) -> float:
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def rec_cmd(t, topic, msg):
    tw = msg.twist if hasattr(msg, 'twist') else msg
    return {'t': t, 'k': 'cmd', 'topic': topic, 'vx': tw.linear.x, 'wz': tw.angular.z}


def rec_odom(t, msg):
    p, v = msg.pose.pose, msg.twist.twist
    return {'t': t, 'k': 'odom', 'x': p.position.x, 'y': p.position.y, 'yaw': yaw_of(p.orientation),
            'vx': v.linear.x, 'wz': v.angular.z}


def rec_amcl(t, msg):
    p, c = msg.pose.pose, msg.pose.covariance
    return {'t': t, 'k': 'amcl', 'x': p.position.x, 'y': p.position.y, 'yaw': yaw_of(p.orientation),
            'sx': math.sqrt(max(c[0], 0.0)), 'sy': math.sqrt(max(c[7], 0.0)), 'syaw': math.sqrt(max(c[35], 0.0)),
            'stamp': stamp_of(msg.header)}


def rec_scan(t, msg):
    return {'t': t, 'k': 'scan', 'amin': msg.angle_min, 'ainc': msg.angle_increment, 'rmin': msg.range_min,
            'rmax': msg.range_max, 'r': [round(r, 3) if math.isfinite(r) else None for r in msg.ranges]}


def rec_safety(t, msg):
    return {'t': t, 'k': 'safety_event', 'channel': msg.channel, 'verdict': msg.verdict, 'reason': msg.reason}


def rec_plan(t, msg, max_pts=300):
    pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
    if len(pts) > max_pts:
        step = len(pts) / max_pts
        pts = [pts[int(i * step)] for i in range(max_pts)] + [pts[-1]]
    return {'t': t, 'k': 'plan', 'pts': [[round(x, 4), round(y, 4)] for x, y in pts]}


def load_bag(path: str) -> tuple[list[dict], dict | None]:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    types = {m.name: m.type for m in reader.get_all_topics_and_types()}
    wanted = {'/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel', '/safety/cmd_vel_out', '/odom', '/amcl_pose', '/plan',
              '/scan', '/collision_monitor_state', '/safety/events', '/nav_test/event',
              '/navigate_to_pose/_action/status'}
    cls, recs, cfg, goal_ids = {}, [], None, set()
    last_scan = -1.0
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic not in wanted or topic not in types:
            continue
        ty = types[topic]
        if ty not in cls:
            try:
                cls[ty] = get_message(ty)
            except (AttributeError, ModuleNotFoundError, ValueError):
                cls[ty] = None
        if cls[ty] is None:
            continue
        t = t_ns * 1e-9
        msg = deserialize_message(data, cls[ty])
        if ty.startswith('geometry_msgs/msg/Twist'):
            recs.append(rec_cmd(t, topic, msg))
        elif topic == '/odom':
            recs.append(rec_odom(t, msg))
        elif topic == '/amcl_pose':
            recs.append(rec_amcl(t, msg))
        elif topic == '/plan':
            recs.append(rec_plan(t, msg))
        elif topic == '/scan':
            if t - last_scan >= 0.1:          # 러너와 같게 10 Hz 로 솎음
                last_scan = t
                recs.append(rec_scan(t, msg))
        elif topic == '/collision_monitor_state':
            recs.append({'t': t, 'k': 'cm_state', 'action': msg.action_type, 'polygon': msg.polygon_name})
        elif topic == '/safety/events':
            recs.append(rec_safety(t, msg))
        elif topic == '/nav_test/event':
            e = json.loads(msg.data)
            if e.get('name') == 'config':
                cfg = e.get('config')
                continue
            if e.get('name') == 'goal_sent' and e.get('goal_id'):
                goal_ids.add(e['goal_id'])
            recs.append(dict(e, k='event', t=e.get('t', t)))
        else:   # action status
            for s in msg.status_list:
                gid = bytes(s.goal_info.goal_id.uuid).hex()
                if not goal_ids or gid in goal_ids:
                    recs.append({'t': t, 'k': 'nav_status', 'status': s.status})
    return recs, cfg


# ───────────────────────────────────────────────────────────── 출력
def format_result(res: dict, agreement: list[dict] | None = None) -> str:
    prov = (', provisional — TBD 기준값 사용: ' + ', '.join(res['tbd_thresholds_used'])) if res['provisional'] else ''
    lines = [f"자동 판정 (보조 근거): {res['label']}  (case={res['case']}, "
             f"timeout={'예' if res['timed_out'] else '아니오'}{prov})",
             '장애물 놓은 시각: ' + ('기록 없음' if res['t_obstacle'] is None else f"t+{res['t_obstacle']:.2f} s")
             + ('' if res['t_gap'] is None else f", 틈 연 시각: t+{res['t_gap']:.2f} s")]
    for name, ph in res['phases'].items():
        mark = '통과' if ph['pass'] else '실패'
        t = '' if ph['t'] is None else f"t+{ph['t']:.2f} s"
        extra = {k: v for k, v in ph.items() if k not in ('pass', 't', 'reason', 'required') and v is not None}
        tail = json.dumps(extra, ensure_ascii=False) if extra else ''
        lines.append(f"  {'*' if ph['required'] else ' '}{name:13s} {mark:4s} {t:12s} {ph['reason']} {tail}")
    lines.append('  (* = 이 사례에서 필요한 항목)')
    if res['order_ok'] is False:
        lines.append('  순서: 정지·재계획이 재개보다 늦음 → 실패')
    if agreement is not None:
        lines.append('사람 체크리스트 대조 (최종 판정은 체크리스트):')
        for a in agreement:
            h = '미기입' if a['human'] is None else ('예' if a['human'] else '아니오')
            s = '—' if a['agree'] is None else ('일치' if a['agree'] else '**불일치**')
            lines.append(f"  {a['item']:11s} 사람 {h:4s} 자동 {'—' if a['auto'] is None else a['auto']!s:5s} {s}")
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--run', help='회차 폴더 (run.yaml + timeseries.jsonl)')
    src.add_argument('--bag', help='rosbag2 폴더 (ROS 2 필요)')
    ap.add_argument('--config', help='설정 yaml (bag 에 config 가 없을 때)')
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--write', action='store_true', help='--run: 결과를 <run>/judge.json 에 저장')
    ap.add_argument('--plot', action='store_true', help='--run: <run>/nav_obstacle.png')
    ap.add_argument('--finalize', action='store_true', help='--run: 체크리스트·영상으로 run.yaml outcome 확정')
    a = ap.parse_args(argv)
    run = None
    if a.run:
        recs, cfg, run = load_run(a.run)
    else:
        recs, cfg = load_bag(a.bag)
    if a.config:
        cfg = load_config(a.config)
    if cfg is None:
        ap.error('설정을 찾지 못함 — --config 로 줄 것')
    res = judge(recs, cfg)
    agreement = compare_checklist(run, res) if run is not None else None
    if a.run and a.write:
        with open(os.path.join(a.run, 'judge.json'), 'w', encoding='utf-8') as f:
            json.dump(res, f, ensure_ascii=False, indent=2)
    if a.run and a.plot:
        print('그림:', plot_run(recs, cfg, res, os.path.join(a.run, 'nav_obstacle.png')))
    print(json.dumps(res, ensure_ascii=False, indent=2) if a.json else format_result(res, agreement))
    if a.run and a.finalize:
        try:
            upd = finalize(run, res)
        except ValueError as e:
            print('[finalize] 확정 못 함:', e)
            return 2
        run.update(upd)
        tmp = os.path.join(a.run, 'run.yaml.tmp')
        with open(tmp, 'w', encoding='utf-8') as f:
            yaml.safe_dump(run, f, allow_unicode=True, sort_keys=False)
        os.replace(tmp, os.path.join(a.run, 'run.yaml'))
        print(f"[finalize] outcome={upd['outcome']} label={upd['label']} (자동 {upd['auto_label']}"
              + (f", 불일치: {', '.join(upd['auto_disagreements'])}" if upd['auto_disagreements'] else '') + ')')
        return 0 if upd['label'] == 'pass' else 1
    return 0 if res['label'] == 'pass' else 1


if __name__ == '__main__':
    sys.exit(main())
