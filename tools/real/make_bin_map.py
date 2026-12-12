#!/usr/bin/env python3
"""경기장 지도에 수거함 3 개를 벽처럼 그려 넣은 지도를 만든다 (12-12 pa05).

수거함은 원래 지도(arena_slam)에 없는 물체라, 수거함 앞에 서면 라이다가 벽 대신 수거함을 보고
AMCL·미션 벽 맞춤 점수가 74~79 (평소 99~100) 로 떨어져 넣기가 몇 cm 빗나갔다.
data/bins.yaml (태그 위치) 에서 미션과 같은 몸통 모양으로 수거함을 '점유' 칸으로 칠한다:
태그 면에서 경기장 쪽(bin_approach 반대)으로 bin_depth, 옆으로 ±bin_half_width 인 사각형 (mission_node binClear 와 같음).

  python3 tools/real/make_bin_map.py --map <arena_slam.yaml> --bins <data/bins.yaml> --out <data/arena_bins.yaml>
"""
import argparse
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image


def bin_cells(tag_x, tag_y, approach, depth, half_width, step=0.01):
    """수거함 몸통 사각형을 채우는 점들 (지도 좌표, m)."""
    ax, ay = -math.cos(approach), -math.sin(approach)  # 태그 → 경기장 쪽
    sx, sy = -ay, ax  # 옆 방향
    pts = []
    for u in np.arange(0.0, depth + 1e-9, step):
        for v in np.arange(-half_width, half_width + 1e-9, step):
            pts.append((tag_x + u * ax + v * sx, tag_y + u * ay + v * sy))
    return pts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", required=True, help="원래 지도 yaml (arena_slam.yaml)")
    ap.add_argument("--bins", required=True, help="data/bins.yaml (can/pet/carton: [x, y, 잰 거리])")
    ap.add_argument("--out", required=True, help="만들 지도 yaml (같은 이름 .pgm 도 만든다)")
    ap.add_argument("--approach-deg", type=float, default=0.0, help="수거함 접근 방향 (lv3.sh BIN_APPROACH_DEG)")
    ap.add_argument("--depth", type=float, default=0.20, help="수거함 깊이 m (mission bin_depth)")
    ap.add_argument("--half-width", type=float, default=0.10, help="수거함 반폭 m (mission bin_half_width)")
    a = ap.parse_args()

    src = Path(a.map)
    meta = yaml.safe_load(src.read_text())
    img = np.array(Image.open(src.parent / meta["image"]))
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    h = img.shape[0]
    occupied = 0 if not meta.get("negate", 0) else 255  # trinary, negate 0: 검정 = 점유

    bins = yaml.safe_load(Path(a.bins).read_text()) or {}
    approach = math.radians(a.approach_deg)
    painted = {}
    for name, v in bins.items():
        n = 0
        for x, y in bin_cells(float(v[0]), float(v[1]), approach, a.depth, a.half_width):
            col = int((x - ox) / res)
            row = h - 1 - int((y - oy) / res)  # pgm 은 위가 y 큰 쪽
            if 0 <= row < h and 0 <= col < img.shape[1] and img[row, col] != occupied:
                img[row, col] = occupied
                n += 1
        painted[name] = n

    out = Path(a.out)
    pgm = out.with_suffix(".pgm")
    Image.fromarray(img).save(pgm)
    meta["image"] = pgm.name
    head = (f"# {src.name} + 수거함 ({Path(a.bins).name}) — tools/real/make_bin_map.py 가 만듦. 직접 고치지 말 것\n")
    out.write_text(head + yaml.safe_dump(meta, allow_unicode=True, sort_keys=False))
    print("수거함 지도 → %s (새로 칠한 칸: %s)" % (out, ", ".join(f"{k} {n}" for k, n in painted.items())))


if __name__ == "__main__":
    main()
