#!/usr/bin/env python3
"""collect.py log.jsonl → 거리 구간별 시연 성공률.
  python3 sweep_report.py <run 폴더 또는 log.jsonl> [--bin 0.02]
r = joint1 축 → 물체 중심 [m]. 로봇 앞면은 joint1 앞 0.169 m (joint1 바퀴축 뒤 94 mm + 앞면 바퀴축 앞 75 mm, 실측)
→ 앞면 → 물체 중심 = r - 0.169, 앞면 → 물체 표면 ≈ 그 값 - 물체 반폭 (캔·페트 2.65 cm, 종이팩 약 2 cm)."""
import argparse
import collections
import json
import os

FRONT = 0.169
ap = argparse.ArgumentParser()
ap.add_argument("path")
ap.add_argument("--bin", type=float, default=0.02)
a = ap.parse_args()
p = os.path.join(a.path, "log.jsonl") if os.path.isdir(a.path) else a.path
rows = [json.loads(line) for line in open(p) if line.strip()]
rows = [r for r in rows if "r" in r and "success" in r]
by = collections.defaultdict(lambda: [0, 0])
byk = collections.defaultdict(lambda: [0, 0])
for r in rows:
    b = round(int(r["r"] / a.bin) * a.bin, 3)
    ok = bool(r["success"])
    by[b][0] += ok
    by[b][1] += 1
    byk[(b, f"{r['cls']}_{r['posture']}")][0] += ok
    byk[(b, f"{r['cls']}_{r['posture']}")][1] += 1
print(f"시도 {len(rows)} 회, 성공 {sum(bool(r['success']) for r in rows)} 회 ({p})\n")
print("r 구간 [m]     앞면→중심 [cm]   성공/시도   성공률")
for b in sorted(by):
    s, n = by[b]
    print(f"{b:.2f}~{b + a.bin:.2f}    {100 * (b - FRONT):5.1f}~{100 * (b + a.bin - FRONT):5.1f}      {s:3d}/{n:<3d}    {100 * s / n:5.0f}%")
print("\n구간 × 종류_자세")
for k in sorted(byk):
    s, n = byk[k]
    print(f"  {k[0]:.2f}  {k[1]:16s} {s}/{n}")
