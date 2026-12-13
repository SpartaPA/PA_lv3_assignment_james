#!/usr/bin/env python3
"""시뮬레이션 실행 결과 요약. 물체가 맞는 수거함에 들어갔는지는 Isaac 의 실제 위치로 판정한다.

  python3 sim/summarize.py sim/runs/<실행>
"""
import glob
import json
import math
import os
import re
import sys


def load_final(path):
    try:
        text = open(path).read()
    except OSError:
        return None
    for line in text.splitlines():
        line = line.strip()
        if line.startswith('{'):
            return json.loads(line)
    return None

def item_center(pose, height):
    """[x, y, z, qw, qx, qy, qz] (원점 = 밑면 중심) → 중심 [x, y, z]: 로컬 +z 의 world 방향 × 높이/2."""
    x, y, z, qw, qx, qy, qz = pose
    ax, ay, az = 2 * (qx * qz + qw * qy), 2 * (qy * qz - qw * qx), 1 - 2 * (qx * qx + qy * qy)
    return [x + ax * height / 2, y + ay * height / 2, z + az * height / 2]


def state_at(transitions, wall):
    """mission.log 의 상태 전이 [(벽시계, '이전 → 다음')] 에서 그 시각의 상태."""
    cur = '시작 전'
    for t, text in transitions:
        if t > wall:
            break
        cur = text.split('→', 1)[1].split('(', 1)[0].strip()
    return cur


def row_durations(rows):
    """truth.jsonl 각 줄이 대표하는 시간 [s, 시뮬레이션]: 다음 줄까지의 t 차이 (마지막 줄은 간격의 중앙값).
    기록 주기(truth_log.py --hz, sim.env TRUTH_HZ)가 1 Hz 가 아니어도 줄 수가 아니라 시간으로 센다."""
    ts = [r.get('t') for r in rows]
    dts = [max(0.0, b - a) for a, b in zip(ts, ts[1:]) if a is not None and b is not None]
    typical = sorted(dts)[len(dts) // 2] if dts else 1.0
    out = []
    for i, t in enumerate(ts):
        nxt = ts[i + 1] if i + 1 < len(ts) else None
        out.append(max(0.0, nxt - t) if t is not None and nxt is not None else typical)
    return out


def amcl_error_stats(rows, limit=0.10):
    """AMCL 위치 오차 [m]: (평균, 최대, limit 를 넘은 시간 [s]) 또는 None (평균·최대는 기록 줄 기준, 시간은 t 기준)."""
    errs, over = [], 0.0
    for r, dt in zip(rows, row_durations(rows)):
        if 'base' in r and 'amcl' in r:
            e = ((r['base'][0] - r['amcl'][0]) ** 2 + (r['base'][1] - r['amcl'][1]) ** 2) ** 0.5
            errs.append(e)
            if e > limit:
                over += dt
    if not errs:
        return None
    return sum(errs) / len(errs), max(errs), over


def truth_report(run, sc):
    """truth.jsonl (sim/truth_log.py): AMCL 오차, 물품이 쓰러진·떨어진 시각과 그때 미션 상태."""
    rows = []
    try:
        rows = [json.loads(l) for l in open(os.path.join(run, 'truth.jsonl')) if l.strip()]
    except (OSError, ValueError):
        pass
    if not rows:
        return []
    out = []
    stats = amcl_error_stats(rows)
    if stats:
        mean, peak, over = stats
        out.append(f'AMCL 위치 오차 (실제 대비): 평균 {mean:.3f} m, 최대 {peak:.3f} m '
                   f'(0.10 m 넘은 시간 {over:.1f} s)')
    transitions = []
    try:
        for l in open(os.path.join(run, 'mission.log')):
            m = re.match(r'\[\w+\] \[([0-9.]+)\] \[mission_master\]: (\w+ → \w+.*)', l)
            if m:
                transitions.append((float(m.group(1)), m.group(2)))
    except OSError:
        pass
    if sc.get('floor_items'):
        # 바닥 배치 (12-03): 처음부터 바닥에 있으므로 처음 위치에서 5 cm 넘게 움직인 첫 시각 (밀림·집음)
        for obj in sc['objects']:
            p0 = None
            for r in rows:
                p = r.get('objects', {}).get(obj['name'])
                if not p:
                    continue
                p0 = p0 or p
                if math.dist(p[:2], p0[:2]) > 0.05:
                    out.append(f'  {obj["name"]} 처음 위치에서 움직임: ({p0[0]:.2f}, {p0[1]:.2f}) → ({p[0]:.2f}, {p[1]:.2f}, '
                               f'z {p[2]:.2f}), 미션 상태 {state_at(transitions, r.get("wall", 0.0))} (sim {r["t"]:.1f} s)')
                    break
        return out
    # 물품 z 는 바닥면 원점: 받침대 위 0.07, 바닥에 서면 ≈0, 누우면 반지름(0.027~0.033). 0.045 아래 = 바닥·수거함 바닥
    for obj in sc['objects']:
        for r in rows:
            p = r.get('objects', {}).get(obj['name'])
            if p and p[2] < 0.045:
                out.append(f'  {obj["name"]} 바닥에 닿음: 위치 ({p[0]:.2f}, {p[1]:.2f}), 미션 상태 '
                           f'{state_at(transitions, r.get("wall", 0.0))} (sim {r["t"]:.1f} s)')
                break
    return out


def mission_logs(run):
    """회차 기록 파일: <run>/<run_id>/mission.jsonl (지금), <run>/mission_*.jsonl (예전)."""
    return sorted(glob.glob(os.path.join(run, '*', 'mission.jsonl'))) + \
        sorted(glob.glob(os.path.join(run, 'mission_*.jsonl')))


def tally_runs(records):
    """회차는 run_start 로 센다. run_end 가 없으면 (노드가 SIGKILL·전원 차단으로 끝남) aborted, 사유 모름.

    records = 기록 파일의 JSON 줄들. 돌려주는 것: run_start 순서대로 회차 dict (run_end 내용, 없으면 채운 값).
    """
    starts, ends = [], {}
    for d in records:
        if d.get('type') == 'run_start':
            starts.append(d)
        elif d.get('type') == 'run_end':
            ends.setdefault(d.get('run_id'), d)
    out = []
    for s in starts:
        e = ends.get(s.get('run_id'))
        if e is None:
            e = {k: s.get(k) for k in ('run_id', 'run_kind', 'test_type', 'env', 'mission_version', 'input_source')}
            e.update(outcome='aborted', reason='unknown (run_end 없음 — 노드가 강제 종료됨)', fail_stage='',
                     interventions=[], autonomous_success=False, missing_end=True,
                     instruction_text=(s.get('instruction') or {}).get('text', ''))
        out.append(e)
    return out


def main(run):
    sc = json.load(open(os.path.join(run, 'scenario.json')))
    here = os.path.dirname(os.path.abspath(__file__))
    if sc.get('world') == 'project3':  # 발제 경기장: 물품·수거함은 에셋 좌표
        sys.path.insert(0, here)
        import p3_assets
        a = p3_assets.arena()
        sc['objects'] = [{'name': i['name'], 'class': i['class'], 'xy': p3_assets.item_center(i)[:2]}
                         for i in p3_assets.round_items(sc['round'])]
        sc['bins'] = [{'class': b['class'], 'xy': b['xy']} for b in a['bins']]
        sc['floor_items'] = not a['stands']
        half = [p3_assets.BIN['depth'] / 2, p3_assets.BIN['width'] / 2]
    else:
        shapes = json.load(open(os.path.join(here, 'objects.json')))
        half = [v / 2 for v in shapes['bin']['inner']]
    final = load_final(os.path.join(run, 'final_objects.txt'))
    if sc.get('world') == 'project3' and final:
        # 발제 물품 원점 = 밑면 중심 (누우면 한쪽 끝). 자세가 있으면 중심으로 판정 (긴 페트는 원점이 10 cm 어긋남)
        poses = load_final(os.path.join(run, 'final_object_poses.txt')) or {}
        assets = {i['name']: i['asset'] for i in p3_assets.round_items(sc['round'])}
        for name, q in poses.items():
            if name in final and name in assets and len(q) == 7:
                final[name] = item_center(q, p3_assets.ITEMS[assets[name]]['height'])
    out = [f"시나리오: {sc.get('description', '')}"]

    cycles, end, records = [], None, []
    for f in mission_logs(run):
        for line in open(f):
            if not line.strip():
                continue
            d = json.loads(line)
            records.append(d)
            if d.get('type') == 'cycle':
                cycles.append(d)
            elif d.get('type') == 'mission_end':
                end = d
    runs = tally_runs(records)
    ok = ('ok', 'success')  # cycle result 는 success | fail (예전 기록은 ok)
    out.append(f'미션 사이클 {len(cycles)}개: 성공 {sum(c["result"] in ok for c in cycles)}, '
               f'실패 {sum(c["result"] not in ok for c in cycles)}')
    for c in cycles:
        out.append(f'  #{c["cycle"]} {c["class"]:6s} {c["result"]:4s} {c["cycle_time_s"]:6.1f}s  {c.get("reason", "")[:90]}')
    if end:
        out.append(f'미션 종료: {end.get("reason", "")}')
    for r in runs:
        iv = r.get('interventions') or []
        out.append(f'회차 {r["run_id"]} ({r.get("run_kind")}/{r.get("test_type")}/{r.get("env")}, '
                   f'{r.get("mission_version")}): {r.get("outcome")}'
                   + (f' @ {r["fail_stage"]}' if r.get('fail_stage') else '')
                   + (f', 개입 {len(iv)}건 → 자율 성공 아님' if iv else '')
                   + (f' — 지시 "{r["instruction_text"]}"' if r.get('instruction_text') else ''))

    try:
        vlm = [l.split('VLM 판단', 1)[1].strip() for l in open(os.path.join(run, 'mission.log')) if 'VLM 판단' in l]
    except OSError:
        vlm = []
    if vlm:
        out.append(f'VLM 판단 {len(vlm)}회:')
        out += ['  ' + re.sub(r'\s+', ' ', v)[:160] for v in vlm]

    ok_all = final is not None
    out.append('배치 판정 (실제 위치):')
    if final is None:
        out.append('  실제 위치를 받지 못함 (/sim/ground_truth/objects)')
    for obj in sc['objects']:
        p = final.get(obj['name']) if final else None
        if p is None:
            ok_all = False
            continue
        where = None
        for b in sc['bins']:
            if abs(p[0] - b['xy'][0]) <= half[0] and abs(p[1] - b['xy'][1]) <= half[1]:
                where = b['class']
        moved = ((p[0] - obj['xy'][0]) ** 2 + (p[1] - obj['xy'][1]) ** 2) ** 0.5
        good = where == obj['class']
        ok_all &= good
        out.append(f'  {obj["name"]:10s} → {where or "수거함 밖":8s} {"OK" if good else "X "} '
                   f'(최종 {p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f} / 처음 위치에서 {moved:.2f} m)')
    out += truth_report(run, sc)
    out.append('결과: 전부 성공' if ok_all else '결과: 실패 있음')
    print('\n'.join(out))


if __name__ == '__main__':
    main(sys.argv[1])
