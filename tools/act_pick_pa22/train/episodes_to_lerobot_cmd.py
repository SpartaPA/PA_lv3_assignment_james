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


def load_episode(folder, meta, action_source="state_next"):
    task = meta["task"]
    if not isinstance(task, str) or not task.strip():
        raise ValueError(f"{folder}: task must be a nonempty string")
    with np.load(folder / "data.npz", allow_pickle=False) as data:
        times = data["t"]
        action_key = "command" if action_source == "command" else "action"
        if action_key not in data:
            raise ValueError(f"{folder}: data.npz is missing {action_key!r} for --action-source {action_source}")
        state, action, env = (np.asarray(data[key], dtype=np.float32)
                              for key in ("state", action_key, "env_state"))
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


def relative_gripper_episode(episode):
    task, paths, states, actions, env = episode
    g0 = states[0, 4]
    states = states.copy()
    actions = actions.copy()
    states[:, 4] -= g0
    actions[:, 4] -= g0
    return task, paths, states, actions, env


def smooth_joints(values, window):
    if window == 1:
        return values.copy()
    left = window // 2
    padded = np.pad(values[:, :4], ((left, window - 1 - left), (0, 0)), mode="edge")
    result = values.copy()
    windows = np.lib.stride_tricks.sliding_window_view(padded, window, axis=0)
    result[:, :4] = windows.mean(axis=-1, dtype=np.float64)
    return result


def compress_still(state, action):
    delta = np.abs(np.diff(state, axis=0))
    still = (delta[:, :4].max(axis=1) < 0.004) & (delta[:, 4] < 0.0005)
    boundaries = np.flatnonzero(np.diff(np.r_[False, still, False])) + 1
    keep = np.ones(len(state), dtype=bool)
    for start, stop in zip(boundaries[::2], boundaries[1::2]):
        if stop - start >= 3:
            keep[start:stop] = False
            keep[start:stop:3] = True
            keep[stop - 1] = True
    keep_idx = np.flatnonzero(keep)
    new_action = action[keep_idx].copy()
    new_action[:-1] = state[keep_idx[1:]]
    return keep_idx, new_action


def lookup_episode_label(folder, labels):
    key = folder.name if folder.name in labels else f"{folder.parent.name}/{folder.name}"
    return labels.get(key)


def lookup_axis(folder, labels):
    entry = lookup_episode_label(folder, labels)
    axis = entry.get("axis") if isinstance(entry, dict) else entry
    if axis is None:
        raise ValueError(f"{folder}: missing or null axis label")
    axis = np.asarray(axis, dtype=np.float32)
    if axis.shape != (3,) or not np.isfinite(axis).all():
        raise ValueError(f"{folder}: expected three finite axis coordinates")
    return axis


def lookup_mask_axis(folder, labels):
    entry = lookup_episode_label(folder, labels)
    if not isinstance(entry, dict) or entry.get("mask_axis") is None:
        raise ValueError(f"{folder}: missing or null mask_axis label")
    try:
        with np.errstate(over="ignore"):
            axis = np.asarray(entry["mask_axis"], dtype=np.float32)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{folder}: expected five finite mask_axis values") from exc
    if axis.shape != (5,) or not np.isfinite(axis).all():
        raise ValueError(f"{folder}: expected five finite mask_axis values")
    return axis


def mask_axis_environment(env, mask_axis):
    result = np.zeros((len(env), 9), dtype=np.float32)
    result[:, :3] = env[0, :3]
    result[:, 3:8] = mask_axis
    return result


def convert(args):
    if args.root.exists() or args.root.is_symlink():
        return 3
    metadata = [json.loads((folder / "meta.json").read_text()) for folder in args.episodes]
    for folder, meta in zip(args.episodes, metadata):
        if meta.get("fps") != args.fps:
            print(f"{folder}: episode fps {meta.get('fps')!r}, expected {args.fps}")
            return 2
    episodes = [load_episode(folder, meta, args.action_source) for folder, meta in zip(args.episodes, metadata)]
    frames_before = sum(len(item[1]) for item in episodes)

    height, width = args.image_size
    features = {
        WRIST: {"dtype": "video" if args.videos else "image", "shape": (height, width, 3),
                "names": ["height", "width", "channel"]},
        STATE: {"dtype": "float32", "shape": (5,), "names": JOINT_NAMES},
        ENVIRONMENT: {"dtype": "float32",
                      "shape": (9 if args.mask_axis_json is not None else 7,), "names": None},
        "action": {"dtype": "float32", "shape": (4 if args.arm_only else 5,),
                   "names": JOINT_NAMES[:4] if args.arm_only else JOINT_NAMES},
    }
    if args.zero_gripper_state:
        # 2026-12-03: gripper reading has a per-boot offset and flops with torque off -> not a usable input
        episodes = [(task, paths, np.concatenate([states[:, :4], np.zeros((len(states), 1), np.float32)], axis=1),
                     actions, env) for task, paths, states, actions, env in episodes]
    if args.gripper_relative:
        episodes = [relative_gripper_episode(episode) for episode in episodes]
    if args.env_onehot_only and args.mask_axis_json is None:
        # 2026-12-05: sim env_state = [object one-hot(3), live object center xyz, 1] -> keep one-hot only (matches real)
        episodes = [(task, paths, states, actions,
                     np.concatenate([env[:, :3], np.zeros((len(env), env.shape[1] - 3), np.float32)], axis=1))
                    for task, paths, states, actions, env in episodes]
    label_path = args.mask_axis_json or args.axis_json
    labels = json.loads(label_path.read_text()) if label_path is not None else None
    for index, (folder, episode) in enumerate(zip(args.episodes, episodes)):
        task, paths, states, actions, env = episode
        if args.smooth_window > 1:
            states = smooth_joints(states, args.smooth_window)
            if args.action_source == "state_next":
                actions = smooth_joints(actions, args.smooth_window)
        if args.compress_still:
            keep_idx, next_actions = compress_still(states, actions)
            actions = actions[keep_idx] if args.action_source == "command" else next_actions
            paths = [paths[i] for i in keep_idx]
            states, env = states[keep_idx], env[keep_idx]
        if args.mask_axis_json is not None:
            env = mask_axis_environment(env, lookup_mask_axis(folder, labels))
        elif args.axis_json is not None:
            env = env.copy()
            env[:, 3:6] = lookup_axis(folder, labels)
            env[:, 6] = 0.0
        if args.arm_only:
            # Slice after compression has rebuilt the full joint and gripper targets.
            actions = actions[:, :4]
        episodes[index] = task, paths, states, actions, env

    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["HF_DATASETS_OFFLINE"] = "1"
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    try:
        dataset = LeRobotDataset.create(
            repo_id=args.repo_id, root=args.root, fps=args.fps,
            features=features, use_videos=args.videos,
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
    if args.compress_still:
        frames_after = sum(len(item[1]) for item in episodes)
        print(f"Compression frames: {frames_before} -> {frames_after}")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episodes", nargs="+", type=Path)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--repo-id", required=True)
    parser.add_argument("--fps", default=10, type=int)
    parser.add_argument("--action-source", choices=("state_next", "command"), default="state_next",
                        help="Read next-state action or teacher command from data.npz")
    parser.add_argument("--image-size", default=(240, 320), type=image_size)
    parser.add_argument("--zero-gripper-state", action="store_true",
                        help="set observation.state[4] (gripper) to 0 (gripper reading not reliable)")
    parser.add_argument("--arm-only", action="store_true",
                        help="action = joint1~4 only (gripper excluded from learning)")
    parser.add_argument("--gripper-relative", action="store_true",
                        help="gripper = value - episode first-frame state gripper (closed reference); state and action")
    parser.add_argument("--env-onehot-only", action="store_true",
                        help="environment_state[3:] = 0 (sim stores live object center = privileged; real has zeros)")
    axis_options = parser.add_mutually_exclusive_group()
    axis_options.add_argument("--axis-json", type=Path,
                              help="write axis coordinates and mode to environment_state[3:]")
    axis_options.add_argument("--mask-axis-json", type=Path,
                              help="write a 9-value environment_state with one-hot, mask axis, and mode")
    parser.add_argument("--smooth-window", default=1, type=int, help="centered joint moving-average window")
    parser.add_argument("--compress-still", action="store_true", help="subsample runs of stationary frames")
    parser.add_argument("--videos", action="store_true",
                        help="store wrist images as mp4 video (2026-12-05: sim PNG frames ~122 KB each, disk limit)")
    args = parser.parse_args()
    if args.gripper_relative and (args.zero_gripper_state or args.arm_only):
        parser.error("--gripper-relative cannot be used with --zero-gripper-state or --arm-only")
    if args.fps <= 0:
        parser.error("fps must be positive")
    if args.smooth_window < 1:
        parser.error("--smooth-window must be positive")
    try:
        status = convert(args)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"{exc}\n")
    if status == 3:
        parser.exit(3, f"Output root already exists: {args.root}\n")
    return status


if __name__ == "__main__":
    raise SystemExit(main())
