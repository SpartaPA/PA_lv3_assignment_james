#!/usr/bin/env python3
"""Lens-0 위치 ↔ 깊이 위치 일치 시험 (인식 파이프라인 4단계: 좌표 변환).

test/fixtures/*.yaml (실물 회차) 에서 같은 물체를 Lens-0 와 깊이 스캔이 둘 다 잡은 짝을 찾아(서로 가장 가까운 것, 0.35 m 안),
로봇에서 본 시선 방향 오차가 tolerance(기본 0.05 m) 안인지 본다. 깊이 위치는 바닥 평면을 사진마다 맞춰 기울기 오차가 적다.
  python3 lens_depth_check.py fixtures/*.yaml      → 실패가 있으면 종료 코드 1
12-13 기록: Lens 위치가 거리에 따라 짧아짐 (0.6 m 에서 7~10 cm, 1.3 m 에서 24~28 cm) — 카메라 기울기 약 3° 오차 모양
"""
import math
import sys

import yaml


def pairs(fx):
    rx, ry = fx['robot'][:2]
    lens = [(l[0], (l[1], l[2])) for l in fx['lens']]
    for k in fx['known']:
        if not lens:
            return
        cls, p = min(lens, key=lambda l: math.dist(l[1], k))
        if math.dist(p, k) > 0.35 or min(fx['known'], key=lambda q: math.dist(q, p)) != k:
            continue
        rk = math.dist((rx, ry), k)
        ux, uy = (k[0] - rx) / rk, (k[1] - ry) / rk
        yield cls, rk, (p[0] - k[0]) * ux + (p[1] - k[1]) * uy


def main(argv):
    tol = 0.05
    fails = n = 0
    for path in argv:
        fx = yaml.safe_load(open(path))
        for cls, rk, err in pairs(fx):
            n += 1
            bad = abs(err) > tol
            fails += bad
            print(f"{fx['run']} {cls:6s} 거리 {rk:.2f} m  Lens-깊이 시선 방향 {err:+.3f} m  {'실패' if bad else '통과'}")
    print(f'\n짝 {n} 개 중 {tol * 100:.0f} cm 넘게 어긋남 {fails} 개')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
