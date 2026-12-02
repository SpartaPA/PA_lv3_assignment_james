"""VLA 어댑터 기록(vla.jsonl) 요약: 판정별 개수, 관측 지연, 거부 이유, Gate 응답, 창 결과.

  python3 sim/vla_summary.py <뿌리>/no_run/vla.jsonl [창 run_id]   # run_id 를 주면 그 창만 (없으면 마지막 창)
"""
import collections
import json
import sys


def percentile(values, q):
    """선형 보간 백분위 (q: 0~100)."""
    v = sorted(values)
    if not v:
        return float('nan')
    k = (len(v) - 1) * q / 100.0
    lo, hi = int(k), min(int(k) + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def main(path, run_id=None):
    rows = [json.loads(line) for line in open(path, encoding='utf-8') if line.strip()]
    # 한 파일에 여러 창이 이어 쓰인다 → 한 창만 (지정 없으면 마지막 window_open 의 run_id)
    if run_id is None:
        opens = [r['run_id'] for r in rows if r.get('type') == 'window_open']
        run_id = opens[-1] if opens else None
    if run_id is not None:
        rows = [r for r in rows if r.get('run_id') == run_id]
    if not rows:
        raise SystemExit(f'기록 없음: {path} ({run_id})')
    steps = [r for r in rows if r.get('type') == 'step']
    gate = [r for r in rows if r.get('type') == 'gate']
    result = next((r for r in rows if r.get('type') == 'result'), None)
    verdicts = collections.Counter(r['verdict'] for r in steps)
    print(f'기록: {path} (창 {run_id})')
    matched = sum(1 for r in rows if r.get('type') == 'gate_event' and r.get('match') == 'source_stamp')
    print(f'Gate 이벤트 source_stamp 매칭: {matched}')
    print('판정: ' + ', '.join(f'{k} {v}' for k, v in sorted(verdicts.items())))
    # 관측 지연 = 받은 시각 − 영상 stamp (실물 지연 측정용, spec §8 상한 0.5 s)
    lat = [r['latency_s'] for r in steps if isinstance(r.get('latency_s'), (int, float))]
    if lat:
        print(f'관측 지연 (받은 시각 − stamp): p50 {percentile(lat, 50):.3f} s, p95 {percentile(lat, 95):.3f} s, '
              f'최대 {max(lat):.3f} s, n={len(lat)}')
    comp = collections.Counter()
    for r in steps:
        for name, c in (r.get('components') or {}).items():
            comp[f"{name}:{c['verdict']}"] += 1
    if comp:
        print('성분: ' + ', '.join(f'{k} {v}' for k, v in sorted(comp.items())))
    reasons = collections.Counter(f"[{r.get('check', '')}] {r['reason']}" for r in steps if r['verdict'] == 'reject')
    for reason, n in reasons.most_common(5):
        print(f'  거부 {n}: {reason}')
    g = collections.Counter(f"{r['channel']}:{r['gate_verdict']}" for r in gate)
    if g:
        print('Gate 응답: ' + ', '.join(f'{k} {v}' for k, v in sorted(g.items())))
    grip = [r['raw'][6] for r in steps if isinstance(r.get('raw'), list) and len(r['raw']) == 7
            and r['raw'][6] is not None]
    if grip:
        print(f'그리퍼 원출력 {min(grip):.4f}~{max(grip):.4f} m (열림 약 0.015 · 닫힘 약 -0.009)')
    if result:
        print(f"결과: {result['outcome']} — {result['reason']} (보냄 {result['sent']}, 거부 {result['rejected']}, "
              f"Gate 거부 {result['gate_rejected']}, converged {result.get('converged', 0)}, "
              f"손끝 오차 {result.get('final_ee_error_m', -1):.4f} m, {result['duration_s']:.1f} s)")
    else:
        print('결과 줄 없음 (어댑터가 창을 닫기 전에 끝남)')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
