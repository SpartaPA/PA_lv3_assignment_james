#!/usr/bin/env python3
"""수동 집기 실물 미션 파라미터 한 파일 만들기 (mission.launch.py params_file 은 하나만 받는다).

  mission.yaml (기본값) ← mission_real_manual.yaml (실물·수동 집기) ← bins.yaml 의 수거함 좌표 (전체 스캔)

  python3 tools/manual_grasp/make_params.py -o ~/lv3_runs/mission_manual.yaml [--bins ~/lv3_runs/bins.yaml]

bins.yaml 은 tools/overview_scan/bin_params.py 가 만든다. 종류마다 bin_pose · bin_approach_pose 만 가져온다.
"""
import argparse
import os
import sys

import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
CFG = os.path.join(REPO, 'ros2', 'mission', 'recycle_mission', 'config')
BIN_KEYS = ('bin_pose', 'bin_approach_pose', 'scan_items')  # scan_items: 전체 스캔 물품 (map) — 미션이 이걸로 기억을 시작


def merge(base, over):
    """dict 를 깊게 덮어쓴다 (over 가 이김). 목록은 통째로 바꾼다."""
    out = dict(base)
    for k, v in over.items():
        out[k] = merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def bins_from(path):
    """bins.yaml → {종류: {bin_pose, bin_approach_pose}}. 노드 이름 구역은 무엇이든 (mission_manager 등)."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    out = {}
    for section in data.values():
        for cls, e in (section.get('ros__parameters') or {}).items():
            if isinstance(e, dict):
                picked = {k: e[k] for k in BIN_KEYS if k in e}
                if picked:
                    out[cls] = picked
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-o', '--output', required=True)
    ap.add_argument('--bins', default=os.path.expanduser('~/lv3_runs/bins.yaml'))
    ap.add_argument('--overlay', action='append', default=None,
                    help='덮어쓸 yaml (여러 번 주면 차례로, 뒤가 이김). 기본 mission_real_manual.yaml. '
                         '예: --overlay .../mission_real_manual.yaml --overlay .../mission_real_papimon.yaml')
    args = ap.parse_args()
    with open(os.path.join(CFG, 'mission.yaml')) as f:
        params = yaml.safe_load(f)
    overlays = args.overlay or [os.path.join(CFG, 'mission_real_manual.yaml')]
    for path in overlays:
        with open(os.path.expanduser(path)) as f:
            params = merge(params, yaml.safe_load(f) or {})
    mm = params['mission_master']['ros__parameters']
    if os.path.isfile(args.bins):
        bins = bins_from(args.bins)
        for cls, e in bins.items():
            if cls in mm.get('classes', []):
                mm[cls] = merge(mm.get(cls, {}), e)
        print(f"수거함 좌표: {', '.join(sorted(bins)) or '없음'} ({args.bins})", file=sys.stderr)
    else:
        print(f'주의: {args.bins} 없음 — 수거함 좌표 없이 만듦 (그 종류는 놓을 곳이 없어 실패)', file=sys.stderr)
    missing = [c for c in mm.get('classes', []) if not mm.get(c, {}).get('bin_pose')]
    if missing:
        print(f"주의: 수거함 좌표 없는 종류 {', '.join(missing)}", file=sys.stderr)
    out = os.path.expanduser(args.output)
    os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
    with open(out, 'w') as f:
        f.write(f'# tools/manual_grasp/make_params.py 가 만듦 (mission.yaml + {' + '.join(os.path.basename(o) for o in overlays)} + 수거함)\n')
        yaml.safe_dump(params, f, allow_unicode=True, sort_keys=False)
    print(f'{out} 에 씀', file=sys.stderr)


if __name__ == '__main__':
    main()
