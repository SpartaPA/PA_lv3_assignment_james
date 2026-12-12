#!/usr/bin/env python3
"""Prepare clean, trimmed real_v6 episodes from real_auto/20261208* for LeRobot conversion.

Key quality guarantees:
1. Keeps only DONE(placed) episodes with valid 5D act_mask_axis.
2. Drops known bad/unsafe outliers (pitch=30 wrist-back cans, shallow PET, chassis clearance < 3.5 cm,
   and 60-deg close lying cartons when safer 75-deg lying cartons exist).
3. Trims every episode to start 2 frames (0.2 s) before gripper-open (state[:, 4] > 0.002),
   removing SWEEP wander frames and 3-4 s frozen Lens-0 inference wait frames.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # 12-12: ik_finish_pa22.py 는 tools/act_pick_pa22 (원본 pa22 경로)
import ik_finish_pa22 as ik  # noqa: E402

# Explicitly excluded episodes verified from 2026-12-08 audit:
# - 111625, 111714: abandoned --finish-pitch 20 (wrist-back j4=-0.75, 2.1 cm LiDAR/chassis)
# - 103251: shallow PET edge grasp (top=0.119 noise, close_after=0.0439)
EXCLUDE_PREFIXES = (
    "20261208T111625",
    "20261208T111714",
    "20261208T103251",
)


def min_chassis_dist(planner: ik.PA22Planner, qs: np.ndarray) -> float:
    min_d = 999.0
    for q in qs:
        if q[1] < -2.0:
            continue
        for link in ("end_effector_link", "link5"):
            p = planner.fk(q, tip=link)[:3, 3]
            dx = max(0.0, p[0] - 0.069, -0.197 - p[0])
            dy = max(0.0, abs(p[1]) - 0.133)
            dz = max(0.0, p[2] - 0.104)
            d = float((dx * dx + dy * dy + dz * dz) ** 0.5)
            if d < min_d:
                min_d = d
    return min_d


def trim_start_index(state: np.ndarray) -> int:
    # Start 2 frames before gripper opens (state[:, 4] > 0.002), after any SWEEP has settled.
    open_idx = np.flatnonzero(state[:, 4] > 0.002)
    if len(open_idx) == 0:
        return 0
    return max(0, int(open_idx[0]) - 2)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", type=Path, default=Path.home() / "act_pick_data/real_auto")
    ap.add_argument("--pattern", default="20261208*")
    ap.add_argument("--out-dir", type=Path, default=Path.home() / "act_pick_data/pa3_clean")
    ap.add_argument("--mask-json", type=Path, default=Path.home() / "act_pick_data/pa3_clean/mask_axis.json")
    ap.add_argument("--min-chassis", type=float, default=0.035, help="m minimum chassis clearance")
    ap.add_argument("--old-lying-carton-min-chassis", type=float, default=0.055,
                    help="m stricter chassis clearance for earlier 60-deg lying cartons (< 12:38)")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    planner = ik.PA22Planner()
    kept = []
    dropped = []
    counts = {}

    for ep in sorted(a.src.glob(a.pattern)):
        mp = ep / "meta.json"
        if not mp.is_file():
            continue
        meta = json.loads(mp.read_text())
        if meta.get("status") != "DONE(placed)":
            continue
        name = ep.name
        if any(name.startswith(pref) for pref in EXCLUDE_PREFIXES):
            dropped.append((name, "explicit_exclude"))
            continue

        ax = meta.get("act_mask_axis")
        if not (isinstance(ax, list) and len(ax) == 5 and all(np.isfinite(ax)) and ax[0] >= 0):
            ax = meta.get("mask_axis")
        if not (isinstance(ax, list) and len(ax) == 5 and all(np.isfinite(ax)) and ax[0] >= 0):
            dropped.append((name, "bad_mask_axis"))
            continue

        with np.load(ep / "data.npz", allow_pickle=False) as d:
            t = np.asarray(d["t"], dtype=np.float64)
            state = np.asarray(d["state"], dtype=np.float32)
            env = np.asarray(d["env_state"], dtype=np.float32)

        start = trim_start_index(state)
        t_trim = t[start:] - t[start]
        s_trim = state[start:].copy()
        e_trim = env[start:].copy()
        if len(s_trim) < 35:
            dropped.append((name, f"too_short_after_trim({len(s_trim)})"))
            continue

        # Check chassis clearance on trimmed active trajectory
        ch_d = min_chassis_dist(planner, s_trim[:, :4])
        cls = meta.get("target_class", "unknown")
        g_z = float(planner.tip(s_trim[-1, :4])[0][2])
        is_lying = g_z < 0.048
        is_old_lying_carton = (cls == "carton" and is_lying and name < "20261208T1238")
        thresh = a.old_lying_carton_min_chassis if is_old_lying_carton else a.min_chassis
        if ch_d < thresh:
            dropped.append((name, f"chassis_too_close({ch_d*100:.1f}cm<{thresh*100:.1f}cm)"))
            continue

        # Rebuild next-state action cleanly
        act_trim = s_trim.copy()
        act_trim[:-1] = s_trim[1:]
        act_trim[-1] = s_trim[-1]

        pose_tag = f"{cls}_{'lie' if is_lying else 'stand'}"
        counts[pose_tag] = counts.get(pose_tag, 0) + 1
        kept.append((ep, meta, ax, start, t_trim, s_trim, act_trim, e_trim, ch_d, pose_tag))

    print(f"Kept {len(kept)} episodes, dropped {len(dropped)}:")
    for k in sorted(counts):
        print(f"  {k:14s}: {counts[k]}")
    print("Dropped:")
    for name, reason in dropped:
        print(f"  - {name}: {reason}")
    total_frames = sum(len(item[5]) for item in kept)
    print(f"Total trimmed frames (before compress-still): {total_frames}")

    if a.dry_run:
        return 0

    if a.out_dir.exists():
        shutil.rmtree(a.out_dir)
    a.out_dir.mkdir(parents=True)
    labels = {}
    for ep, meta, ax, start, t_trim, s_trim, act_trim, e_trim, ch_d, pose_tag in kept:
        dst = a.out_dir / ep.name
        rgb_dst = dst / "rgb"
        rgb_dst.mkdir(parents=True)
        for new_i in range(len(s_trim)):
            src_png = ep / "rgb" / f"{start + new_i:06d}.png"
            os.symlink(src_png, rgb_dst / f"{new_i:06d}.png")
        np.savez(dst / "data.npz", t=t_trim, state=s_trim, action=act_trim, env_state=e_trim)
        new_meta = dict(meta)
        new_meta["num_frames"] = int(len(s_trim))
        new_meta["trimmed_start_frame"] = int(start)
        new_meta["min_chassis_m"] = round(ch_d, 4)
        new_meta["pose_tag"] = pose_tag
        (dst / "meta.json").write_text(json.dumps(new_meta, ensure_ascii=False, indent=2))
        labels[ep.name] = {"mask_axis": [float(v) for v in ax]}

    a.mask_json.write_text(json.dumps(labels, indent=2))
    print(f"Wrote {len(kept)} clean episodes to {a.out_dir} and labels to {a.mask_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
