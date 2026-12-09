#!/usr/bin/env python3
"""손목 카메라 사진들 → 360° 파노라마 (equirectangular). 시뮬레이션 배경(Isaac Dome Light)·실물 비교용.

tools/overview_scan/overview_scan.py capture 결과 폴더 (capture.json + shotN.jpg) 를 읽는다. 각 사진의
T_base_cam (base_footprint ← camera_color_optical_frame) 과 camera_info K 로, 파노라마의 각 방향을 사진 화소에 직접
투영해 이어 붙인다 (특징점 맞추기 없음 → 흰 벽처럼 무늬 없는 곳도 어긋나지 않음). 카메라 위치 차이(팔 회전 반경
약 0.1 m) 는 무시한다: 먼 배경에 맞춘 것이라 가까운 물체는 이음매에서 조금 어긋난다.

  python3 tools/panorama/stitch.py ~/lv3_logs/pano/<시각> -o pano.png          # 4096 × 2048
  python3 tools/panorama/stitch.py <dir> -o pano.png --width 2048 --coverage cov.png

좌표: 가운데 열 = 차체 정면 (base_footprint +x), 왼쪽으로 갈수록 왼쪽 (+y, 반시계). 위 = +z.
못 찍은 방향은 검정 (--coverage 로 찍힌 곳 그림).
"""
import argparse
import json
import math
import os
import sys

import cv2
import numpy as np


def directions(width, height):
    """equirect 화소마다 base 좌표 단위 방향 (H, W, 3)."""
    lon = (0.5 - (np.arange(width) + 0.5) / width) * 2 * math.pi       # 가운데 0, 왼쪽 +
    lat = (0.5 - (np.arange(height) + 0.5) / height) * math.pi         # 위 +
    lon, lat = np.meshgrid(lon, lat)
    return np.stack([np.cos(lat) * np.cos(lon), np.cos(lat) * np.sin(lon), np.sin(lat)], axis=-1)


def project(dirs, T_base_cam, K, size, mask=None):
    """방향 → 사진 화소 (map_x, map_y, 가중치). 사진 밖·뒤쪽은 가중치 0. 가장자리로 갈수록 가중치가 줄어 이음매를 섞는다."""
    w, h = size
    d = dirs @ np.asarray(T_base_cam, float)[:3, :3]    # R^T d (행벡터)
    z = d[..., 2]
    ok = z > 1e-6
    zs = np.where(ok, z, 1.0)
    u = K[0][0] * d[..., 0] / zs + K[0][2]
    v = K[1][1] * d[..., 1] / zs + K[1][2]
    ok &= (u >= 0) & (u <= w - 1) & (v >= 0) & (v <= h - 1)
    if mask is not None:   # 사진에서 버릴 사각형 [x0, y0, x1, y1] (화소, 예: 아래에 찍힌 그리퍼)
        x0, y0, x1, y1 = mask
        ok &= ~((u >= x0) & (u <= x1) & (v >= y0) & (v <= y1))
    edge = np.minimum(np.minimum(u, w - 1 - u) / (w / 2), np.minimum(v, h - 1 - v) / (h / 2))
    weight = np.where(ok, np.clip(edge, 0, 1) + 1e-3, 0.0)
    return u.astype(np.float32), v.astype(np.float32), weight.astype(np.float32)


def stitch(shots, K, width=4096, height=None, mask=None):
    """shots: [(BGR 사진, T_base_cam 4×4)] → (파노라마 BGR uint8, 찍힌 곳 bool)."""
    height = height or width // 2
    dirs = directions(width, height)
    acc = np.zeros((height, width, 3), np.float32)
    wsum = np.zeros((height, width), np.float32)
    for img, T in shots:
        mx, my, wt = project(dirs, T, K, (img.shape[1], img.shape[0]), mask)
        if not wt.any():
            continue
        sample = cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT).astype(np.float32)
        acc += sample * wt[..., None]
        wsum += wt
    covered = wsum > 0
    pano = np.zeros_like(acc)
    pano[covered] = acc[covered] / wsum[covered][:, None]
    return np.clip(pano, 0, 255).astype(np.uint8), covered


def fill(pano, covered):
    """못 찍은 곳 채우기 (Dome Light 배경용): 각 열에서 찍힌 맨 위 색을 위로, 맨 아래 색을 아래로 늘인다.
    검정으로 두면 시뮬레이션 하늘·조명이 어두워진다."""
    out = pano.copy()
    for x in range(pano.shape[1]):
        ys = np.where(covered[:, x])[0]
        if len(ys) == 0:
            continue
        out[:ys[0], x] = pano[ys[0], x]
        out[ys[-1] + 1:, x] = pano[ys[-1], x]
    return out


def load_capture(folder):
    """capture.json + shotN.jpg → (shots, K)."""
    with open(os.path.join(folder, 'capture.json')) as f:
        cap = json.load(f)
    K = np.asarray(cap['camera_info']['K'], float).reshape(3, 3)
    shots = []
    for s in cap['shots']:
        img = cv2.imread(os.path.join(folder, s['name'] + '.jpg'))
        if img is None:
            print(f"{s['name']}.jpg 못 읽음 — 건너뜀", file=sys.stderr)
            continue
        shots.append((img, np.asarray(s['T_base_cam'], float)))
    return shots, K


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('dir', help='overview_scan capture 폴더 (capture.json)')
    p.add_argument('-o', '--out', default='', help='출력 PNG (기본 <dir>/pano.png)')
    p.add_argument('--width', type=int, default=4096)
    p.add_argument('--coverage', default='', help='찍힌 곳 흑백 그림 PNG')
    p.add_argument('--mask', default='', help='사진마다 버릴 사각형 x0,y0,x1,y1 [화소] (예: 그리퍼 30,250,460,480)')
    p.add_argument('--fill', action='store_true', help='못 찍은 위·아래를 가장자리 색으로 채움 (Dome Light 용)')
    a = p.parse_args(argv)
    shots, K = load_capture(a.dir)
    if not shots:
        print('사진 없음', file=sys.stderr)
        return 2
    mask = [float(v) for v in a.mask.split(',')] if a.mask else None
    pano, covered = stitch(shots, K, a.width, mask=mask)
    out = a.out or os.path.join(a.dir, 'pano.png')
    cv2.imwrite(out, fill(pano, covered) if a.fill else pano)
    if a.coverage:
        cv2.imwrite(a.coverage, covered.astype(np.uint8) * 255)
    rows = covered.any(axis=1)
    top = np.argmax(rows)
    bottom = len(rows) - 1 - np.argmax(rows[::-1])
    h = covered.shape[0]
    print(f'{out}: 사진 {len(shots)} 장, 찍힌 곳 {covered.mean() * 100:.0f} %, '
          f'세로 {90 - top / h * 180:.0f}° ~ {90 - bottom / h * 180:.0f}°, 가로 가운데 줄 {covered[h // 2].mean() * 100:.0f} %')
    return 0


if __name__ == '__main__':
    sys.exit(main())
