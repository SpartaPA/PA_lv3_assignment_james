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


def trim_idle(states, tol):
    """앞뒤 정지 구간 자르기: 첫 프레임에서 tol 이상 움직이기 직전 ~ 마지막 프레임과 tol 이상 다른 마지막 프레임 다음까지."""
    arm = states[:, :4]
    moved = np.flatnonzero(np.abs(arm - arm[0]).max(axis=1) > tol)
    settled = np.flatnonzero(np.abs(arm - arm[-1]).max(axis=1) > tol)
    if not moved.size:
        return slice(0, len(states))
    return slice(max(moved[0] - 1, 0), min(settled[-1] + 2, len(states)))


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
    if args.joint_offset is not None:
        # 관절 영점 변경(예: Homing Offset → 0) 전에 모은 데이터를 새 영점 기준으로: state·action 관절 1~4 에 더함
        shift = np.asarray(args.joint_offset, np.float32)
        episodes = [(task, paths, states + np.r_[shift, 0], actions + np.r_[shift, 0], env)
                    for task, paths, states, actions, env in episodes]
    if args.trim_idle > 0:
        cut = [trim_idle(item[2], args.trim_idle) for item in episodes]
        print("trim-idle frames kept:", [f"{c.start}-{c.stop}/{len(item[1])}" for c, item in zip(cut, episodes)])
        episodes = [(task, paths[c], states[c], actions[c], env[c])
                    for c, (task, paths, states, actions, env) in zip(cut, episodes)]
    if args.zero_gripper_state:
        # 2026-12-03: gripper reading has a per-boot offset and flops with torque off -> not a usable input
        episodes = [(task, paths, np.concatenate([states[:, :4], np.zeros((len(states), 1), np.float32)], axis=1),
                     actions, env) for task, paths, states, actions, env in episodes]
    if args.hold_frames > 0:
        k = args.hold_frames
        episodes = [(task, list(paths) + [paths[-1]] * k,
                     np.concatenate([states, np.repeat(states[-1:], k, 0)]),
                     np.concatenate([actions, np.repeat(states[-1:], k, 0)]),
                     np.concatenate([env, np.repeat(env[-1:], k, 0)]))
                    for task, paths, states, actions, env in episodes]
    if args.copies > 1:
        episodes = [ep for ep in episodes for _ in range(args.copies)]
    if args.state_noise > 0:
        rng = np.random.default_rng(args.seed)
        noisy = []
        for task, paths, states, actions, env in episodes:
            states = states.copy()
            states[:, :4] += rng.normal(0, args.state_noise, (len(states), 4)).astype(np.float32)
            noisy.append((task, paths, states, actions, env))
        episodes = noisy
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
    parser.add_argument("--state-noise", type=float, default=0.0,
                        help="rad: Gaussian noise on the joint1-4 state input (2026-12-05: scripted demos leak the goal "
                             "through the state, the policy ignored the camera)")
    parser.add_argument("--hold-frames", type=int, default=0,
                        help="append this many frames holding the last pose (last image, action = last state): "
                             "2026-12-05 scripted demos end on arrival, so the policy never learned to stop")
    parser.add_argument("--copies", type=int, default=1, help="write each episode this many times (fresh noise each)")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--image-size", default=(240, 320), type=image_size)
    parser.add_argument("--zero-gripper-state", action="store_true",
                        help="set observation.state[4] (gripper) to 0 (gripper reading not reliable)")
    parser.add_argument("--arm-only", action="store_true",
                        help="action = joint1~4 only (gripper excluded from learning)")
    parser.add_argument("--joint-offset", type=lambda v: [float(x) for x in v.split(",")],
                        help="j1,j2,j3,j4 rad added to state/action (영점 변경 반영; tools/dxl/opencr_dump.sh zero 의 변화값)")
    parser.add_argument("--trim-idle", type=float, default=0.0,
                        help="rad: drop leading/trailing frames where the arm moved less than this (0 = off, 0.01 권장)")
    args = parser.parse_args()
    if args.joint_offset is not None and len(args.joint_offset) != 4:
        parser.error("--joint-offset needs 4 values")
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
