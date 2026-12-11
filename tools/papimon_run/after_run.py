#!/usr/bin/env python3
"""회차 기록 수집 (제출 문서용). stop 끝에서 자동 실행, 직접: python3 ~/lv3_runs/after_run.py [회차폴더]
<회차>/evidence/summary.md + evidence.json 을 만들고 ~/lv3_runs/results.csv 에 한 줄 덧붙인다."""
import csv, hashlib, json, os, re, subprocess, sys, time
from pathlib import Path

H = Path.home(); RUNS = H / 'lv3_runs'; REPO = H / 'PA_lv3_assignment_james'


def sh(cmd, t=15):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=t).stdout.strip()
    except subprocess.TimeoutExpired:
        return ''


def sha(p):
    try:
        return hashlib.sha256(Path(p).read_bytes()).hexdigest()[:16]
    except OSError:
        return ''


run = Path(sys.argv[1]) if len(sys.argv) > 1 else max(RUNS.glob('2026*-*-*'), key=lambda p: p.stat().st_mtime)
run = run.resolve(); rid = run.name
ev = {'run_id': rid, 'collected_at': time.strftime('%Y-%m-%d %H:%M:%S')}
rows = []
try:
    rows = [json.loads(l) for l in open(run / 'mission.jsonl') if l.strip()]
except OSError:
    pass
rs = next((r for r in rows if r.get('type') == 'run_start'), {})
re_ = next((r for r in reversed(rows) if r.get('type') == 'run_end'), {})
cycles = [r for r in rows if r.get('type') == 'cycle']
ev['run'] = {'kind': rs.get('run_kind'), 'start': rs.get('wall_start'), 'outcome': re_.get('outcome'), 'duration_s': re_.get('duration_s'),
             'succeeded': re_.get('succeeded'), 'failed': re_.get('failed'), 'fail_stage': re_.get('fail_stage'),
             'reason': re_.get('reason'), 'instruction': re_.get('instruction_text'), 'cycles': len(cycles),
             'types': {t: sum(1 for r in rows if r.get('type') == t) for t in sorted({r.get('type') for r in rows})}}
# 설정 스냅샷
pr = (REPO / 'tools/act_pick_pa22/pick_robot.sh').read_text()
ev['config'] = {
    'git_commit': sh(f'git -C {REPO} rev-parse --short HEAD'), 'git_branch': sh(f'git -C {REPO} branch --show-current'),
    'git_dirty_files': sh(f'git -C {REPO} status --short').splitlines()[:60],
    'mission_params_sha': sha(RUNS / 'mission_papimon.yaml'), 'run_start_params_sha': rs.get('params_sha256') or rs.get('params_file_sha256'),
    'pick_args': re.search(r'ARGS=\(.*', pr).group(0) if re.search(r'ARGS=\(.*', pr) else '',
    'pick_model': sh('grep -h "집기 모델" %s/pick_handover/pick_*.log 2>/dev/null | tail -1' % RUNS),
    'nav2_inflation': sh(f'grep -n "inflation_radius\\|cost_scaling" {REPO}/ros2/control/recycle_navigation/config/nav2_params.yaml').splitlines(),
    'papimon_ip': (H / '.papimon_ip').read_text().strip() if (H / '.papimon_ip').exists() else ''}
# bag
bags = sorted((RUNS / 'run_bags').glob('*_mission'), key=lambda p: p.stat().st_mtime)
bag = bags[-1] if bags else None
ev['bag'] = {'path': str(bag) if bag else '', 'metadata': bool(bag and (bag / 'metadata.yaml').exists()),
             'size': sh(f'du -sh {bag} | cut -f1') if bag else ''}
# 집기 기록 (이 회차)
pick = []
for f in sorted((RUNS / 'pick_handover').glob('*.jsonl')):
    for l in open(f):
        try:
            d = json.loads(l)
        except ValueError:
            continue
        if d.get('run_id') == rid:
            pick.append(d)
ev['pick'] = pick
ev['pick_logs'] = sorted(str(p) for p in (RUNS / 'pick_handover').glob('pick_*.log') if p.stat().st_mtime >= run.stat().st_ctime - 3600)[-6:]
ev['act_runs'] = sorted(str(p) for p in (REPO / 'tools/act_pick_pa22/act_runs').glob('*'))[-6:]
ev['watch_log'] = str(max((RUNS / 'watch').glob('*.log'), key=lambda p: p.stat().st_mtime, default=''))
vlm = RUNS / rid / 'vlm'
ev['vlm_inputs'] = sorted(str(p) for p in vlm.glob('*.jpg'))[:50] if vlm.exists() else []
# 로봇 상태
ev['papimon'] = sh("ssh -o ConnectTimeout=4 -o BatchMode=yes papimon \"df -m / | awk 'NR==2{print \\$4}'; iw dev wlan0 link | awk '/SSID|signal/'; grep -c 'no status packet' ~/bringup_bg.log\"").splitlines()
out = run / 'evidence'; out.mkdir(exist_ok=True)
(out / 'evidence.json').write_text(json.dumps(ev, ensure_ascii=False, indent=1, default=str))
r = ev['run']
md = [f'# 회차 기록 {rid}', '', f'- 종류 {r["kind"]} · 시작 {r["start"]} · 결과 **{r["outcome"]}** · {r["duration_s"]} s · 성공 {r["succeeded"]} / 실패 {r["failed"]}',
      f'- 실패 단계 {r["fail_stage"]} · 사유 {r["reason"]}', f'- 지시문 "{r["instruction"]}" · 사이클 {r["cycles"]}',
      f'- git {ev["config"]["git_branch"]}@{ev["config"]["git_commit"]} (미커밋 파일 {len(ev["config"]["git_dirty_files"])} 개) · 파라미터 sha {ev["config"]["mission_params_sha"]}',
      f'- 집기 설정 `{ev["config"]["pick_args"]}`', f'- bag {ev["bag"]["path"]} (metadata {"있음" if ev["bag"]["metadata"] else "없음"}, {ev["bag"]["size"]})',
      f'- 집기 요청 {sum(1 for d in pick if d.get("event") == "start")} 건: ' + ', '.join(f'{d.get("event")}:{d.get("label") or d.get("why") or ""}' for d in pick if d.get('event') in ('result',)),
      f'- papimon {ev["papimon"]}', f'- 감시 로그 {ev["watch_log"]}', f'- Nav2 팽창 {ev["config"]["nav2_inflation"]}', '',
      '※ practice 회차는 평가 지표(성공률·사이클 타임)로 쓰지 않는다. 제출 수치는 run_kind: eval 회차 + tools/metrics 재계산 기준.']
(out / 'summary.md').write_text('\n'.join(md) + '\n')
csvp = RUNS / 'results.csv'; new = not csvp.exists()
with open(csvp, 'a', newline='') as f:
    w = csv.writer(f)
    if new:
        w.writerow(['run_id', 'kind', 'start', 'outcome', 'duration_s', 'succeeded', 'failed', 'fail_stage', 'pick_requests', 'git', 'params_sha', 'bag'])
    w.writerow([rid, r['kind'], r['start'], r['outcome'], r['duration_s'], r['succeeded'], r['failed'], r['fail_stage'], sum(1 for d in pick if d.get('event') == 'start'),
                ev['config']['git_commit'], ev['config']['mission_params_sha'], ev['bag']['path']])
print(f'회차 기록 저장: {out}/summary.md · results.csv 한 줄 추가')
