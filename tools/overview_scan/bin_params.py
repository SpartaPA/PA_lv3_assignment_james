#!/usr/bin/env python3
"""전체 스캔 결과(summary.json)의 수거함·물품 위치 → mission 파라미터 yaml.

  python3 tools/overview_scan/bin_params.py -o ~/lv3_runs/bins.yaml            # 가장 최근 스캔
  python3 tools/overview_scan/bin_params.py ~/lv3_runs/scans/<시각>/summary.json

summary.json 의 수거함마다 xy (상자 중심, map), facing (중심에서 입구 쪽 방향), approach (입구 앞 자세) 가 있다.
  bin_center        = [x, y, facing] — mission bin_place_aim (라이다로 수거함을 재서 겨냥해 놓기) 이 쓴다
  bin_pose          = 중심 + front_m · facing 방향, yaw = facing + π (로봇이 수거함을 바라보고 front_m 앞에 섬,
                      front_m = manipulation.yaml place.front 의 x. bin_place_aim 이 아닐 때 쓴다)
  bin_approach_pose = approach (스캔이 계산한 입구 앞 0.45 m 자세) — Nav2 는 여기까지, 그 뒤는 odom 직진
summary.json 의 items (VLM 이 찾은 바닥 물품) 는 종류별로
  scan_items        = [x1, y1, x2, y2, ...] (map) — mission search 가 제자리 회전 전에 이 자리부터 가서 다시 본다
"""
import argparse
import glob
import json
import math
import os
import sys

FRONT_M = 0.22   # manipulation.yaml place.front x: 수거함 중심이 차체 중심 앞 0.22 m


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def bin_entry(b, front_m=FRONT_M):
    """summary.json 의 수거함 하나 → {bin_center, bin_pose, bin_approach_pose} (map, 소수 셋째 자리)."""
    x, y = b["xy"]
    f = b["facing"]
    pose = [x + front_m * math.cos(f), y + front_m * math.sin(f), wrap(f + math.pi)]
    out = {"bin_center": [round(v, 3) for v in (x, y, f)], "bin_pose": [round(v, 3) for v in pose]}
    if b.get("approach"):
        out["bin_approach_pose"] = [round(v, 3) for v in b["approach"]]
    return out


def scan_items(items):
    """summary.json items → {종류: [x1, y1, x2, y2, ...]} (map, 소수 셋째 자리)."""
    out = {}
    for it in items:
        out.setdefault(it["class"], []).extend(round(v, 3) for v in it["xy"])
    return out


def latest_summary(root):
    found = sorted(glob.glob(os.path.join(root, "*", "summary.json")))
    return found[-1] if found else None


def to_yaml(source, bins):
    """mission_manager 파라미터 yaml 문자열 (yaml 모듈 없이 — 값이 숫자 목록뿐)."""
    lines = [f"# {source} 에서 만듦 (tools/overview_scan/bin_params.py)",
             "mission_manager:", "  ros__parameters:"]
    for name, e in bins.items():
        lines.append(f"    {name}:")
        for key, v in e.items():
            lines.append(f"      {key}: [{', '.join(f'{c:.3f}' for c in v)}]")
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("summary", nargs="?", help="summary.json (기본: ~/lv3_runs/scans 의 가장 최근)")
    ap.add_argument("-o", "--output", help="쓸 yaml 파일 (기본: 화면)")
    ap.add_argument("--front", type=float, default=FRONT_M, help="수거함 중심 ↔ 차체 중심 거리 [m]")
    args = ap.parse_args()

    root = os.path.join(os.environ.get("LV3_RUN_DIR") or os.path.expanduser("~/lv3_runs"), "scans")
    path = args.summary or latest_summary(root)
    if not path or not os.path.isfile(path):
        sys.exit(f"summary.json 없음 ({path or root})")
    with open(path) as fp:
        summary = json.load(fp)
    bins = {name: bin_entry(b, args.front) for name, b in sorted(summary.get("bins", {}).items())}
    if not bins:
        sys.exit(f"{path}: 찾은 수거함이 없음")
    for name, xy in scan_items(summary.get("items", [])).items():
        bins.setdefault(name, {})["scan_items"] = xy
        print(f"{name} 물품 {len(xy) // 2} 개 → scan_items", file=sys.stderr)
    for name in summary.get("missing_bins", []):
        print(f"주의: {name} 수거함은 스캔에서 못 찾음 — 그 종류는 bin_pose 가 비어 실패한다", file=sys.stderr)

    text = to_yaml(path, bins)
    if args.output:
        with open(os.path.expanduser(args.output), "w") as fp:
            fp.write(text)
        print(f"{args.output} 에 씀 ({', '.join(bins)})", file=sys.stderr)
    else:
        sys.stdout.write(text)


if __name__ == "__main__":
    main()
