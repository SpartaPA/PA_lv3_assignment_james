#!/usr/bin/env python3
"""Write shared real/Isaac episodes to a local LeRobot v3 dataset."""
import argparse
import json
import os
from pathlib import Path

import numpy as np
from PIL import Image

WRIST = "observation.images.wrist"
STATE = "observation.state"
ENVIRONMENT = "observation.environment_state"
JOINT_NAMES = ["j1", "j2", "j3", "j4", "gripper"]


def image_size(value):
    try:
        height, width = map(int, value.lower().split("x"))
        if height > 0 and width > 0:
            return height, width
    except ValueError:
        pass
    raise argparse.ArgumentTypeError("Expected HxW with positive dimensions")


def load_episode(folder, meta):
    task = meta["task"]
    if not isinstance(task, str) or not task.strip():
        raise ValueError(f"{folder}: task must be a nonempty string")
    with np.load(folder / "data.npz", allow_pickle=False) as data:
        times = data["t"]
        state, action, env = (np.asarray(data[key], dtype=np.float32)
                              for key in ("state", "action", "env_state"))
    count = times.size
    if (not count or times.shape != (count,) or not np.isfinite(times).all()
            or times[0] != 0 or np.any(np.diff(times) <= 0)):
        raise ValueError(f"{folder}: expected nonempty increasing frame times starting at 0")
    for values, width in ((state, 5), (action, 5), (env, 7)):
        if values.shape != (count, width) or not np.isfinite(values).all():
            raise ValueError(f"{folder}: expected finite arrays with shapes (T,5), (T,5), (T,7)")
    paths = [folder / "rgb" / f"{index:06d}.png" for index in range(count)]
    for path in paths:
        if not path.is_file():
            raise ValueError(f"Missing image: {path}")
    return task, paths, state, action, env


def convert(args):
    if args.root.exists() or args.root.is_symlink():
        return 3
    metadata = [json.loads((folder / "meta.json").read_text()) for folder in args.episodes]
    for folder, meta in zip(args.episodes, metadata):
        if meta.get("fps") != args.fps:
            print(f"{folder}: episode fps {meta.get('fps')!r}, expected {args.fps}")
            return 2
    episodes = [load_episode(folder, meta) for folder, meta in zip(args.episodes, metadata)]
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["HF_DATASETS_OFFLINE"] = "1"
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    height, width = args.image_size
    features = {
        WRIST: {"dtype": "image", "shape": (height, width, 3),
                "names": ["height", "width", "channel"]},
        STATE: {"dtype": "float32", "shape": (5,), "names": JOINT_NAMES},
        ENVIRONMENT: {"dtype": "float32", "shape": (7,), "names": None},
        "action": {"dtype": "float32", "shape": (4 if args.arm_only else 5,),
                   "names": JOINT_NAMES[:4] if args.arm_only else JOINT_NAMES},
    }
    if args.zero_gripper_state:
        # 2026-12-03: gripper reading has a per-boot offset and flops with torque off -> not a usable input
        episodes = [(task, paths, np.concatenate([states[:, :4], np.zeros((len(states), 1), np.float32)], axis=1),
                     actions, env) for task, paths, states, actions, env in episodes]
    if args.arm_only:
        # 2026-12-03: 그리퍼는 학습하지 않음(실행 때 규칙으로 열기/닫기). state에는 입력으로 남김.
        episodes = [(task, paths, states, actions[:, :4], env) for task, paths, states, actions, env in episodes]
    try:
        dataset = LeRobotDataset.create(
            repo_id=args.repo_id, root=args.root, fps=args.fps,
            features=features, use_videos=False,
        )
    except FileExistsError:
        if args.root.exists() or args.root.is_symlink():
            return 3
        raise
    try:
        for task, paths, states, actions, env_states in episodes:
            for path, state, action, env in zip(paths, states, actions, env_states):
                with Image.open(path) as image:
                    rgb = image.convert("RGB").resize((width, height), Image.Resampling.BILINEAR)
                dataset.add_frame({
                    WRIST: np.asarray(rgb), STATE: state, ENVIRONMENT: env,
                    "action": action, "task": task,
                })
            dataset.save_episode()
    finally:
        dataset.finalize()
    print(f"Saved {len(episodes)} episodes, {sum(len(item[1]) for item in episodes)} frames to {args.root}")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episodes", nargs="+", type=Path)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--repo-id", required=True)
    parser.add_argument("--fps", default=10, type=int)
    parser.add_argument("--image-size", default=(240, 320), type=image_size)
    parser.add_argument("--zero-gripper-state", action="store_true",
                        help="set observation.state[4] (gripper) to 0 (gripper reading not reliable)")
    parser.add_argument("--arm-only", action="store_true",
                        help="action = joint1~4 only (gripper excluded from learning)")
    args = parser.parse_args()
    if args.fps <= 0:
        parser.error("fps must be positive")
    try:
        status = convert(args)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"{exc}\n")
    if status == 3:
        parser.exit(3, f"Output root already exists: {args.root}\n")
    return status


if __name__ == "__main__":
    raise SystemExit(main())
