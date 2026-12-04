#!/usr/bin/env python3
"""실기 결과 요약: act_runs/*/log.jsonl → 물체별 시도 수, 잡음 비율(95% Wilson 구간), 실패 유형, 걸린 시간.

  python3 tools/act_pick/eval/summarize_runs.py tools/act_pick/act_runs [--since 20261205]

'잡음' = 그리퍼가 닫힘 기준값보다 덜 닫힘(DONE(holding)) — 자동 판정. 놓기·운반 성공은 사람이 따로 기록.
dry-run(--execute 없음)과 start 기록이 없는 옛 로그는 제외.
"""
import argparse
import json
import math
from collections import Counter, defaultdict
from pathlib import Path


def wilson(k, n, z=1.96):
    if n == 0:
        return 0.0, 0.0
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def load(run_dir):
    ev = [json.loads(line) for line in (run_dir / "log.jsonl").read_text().splitlines() if line.strip()]
    start = next((e for e in ev if e["event"] == "start"), None)
    end = next((e for e in ev if e["event"] == "end"), None)
    if not start or not start.get("execute") or not end:
        return None
    return start["cls"], end["status"], end["t"] - start["t"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", type=Path)
    ap.add_argument("--since", default="", help="이 이름(YYYYMMDD_HHMMSS) 이후 실행만")
    a = ap.parse_args()
    by = defaultdict(list)
    for d in sorted(p for p in a.runs.iterdir() if (p / "log.jsonl").exists() and p.name >= a.since):
        r = load(d)
        if r:
            by[r[0]].append(r[1:])
    print(f"{'물체':8s} {'시도':>4s} {'잡음':>4s}  비율   95% 구간      평균 시간  실패 유형")
    for cls, rows in sorted(by.items()):
        k = sum(s == "DONE(holding)" for s, _ in rows)
        lo, hi = wilson(k, len(rows))
        fails = Counter(s for s, _ in rows if s != "DONE(holding)")
        print(f"{cls:8s} {len(rows):4d} {k:4d}  {k / len(rows):4.0%}  {lo:4.0%}~{hi:4.0%}   "
              f"{sum(t for _, t in rows) / len(rows):6.1f} s   {dict(fails)}")
    if any(len(r) < 20 for r in by.values()):
        print("시도 20회 미만인 물체는 구간이 넓어 비교 근거로 약함")


if __name__ == "__main__":
    main()
