#!/usr/bin/env python3
"""Convert one rosbag2 recording to a shared real/Isaac episode."""
import argparse
from bisect import bisect_right
from collections import Counter
from io import BytesIO
import json
from pathlib import Path

import numpy as np
from PIL import Image
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

NS = 1_000_000_000
JOINTS = ("joint1", "joint2", "joint3", "joint4", "gripper_left_joint")
CLASSES = ("can", "pet", "carton")


def header_time(message):
    stamp = message.header.stamp
    return stamp.sec * NS + stamp.nanosec


def read_bag(args):
    metadata = yaml.safe_load((args.bag / "metadata.yaml").read_text())
    storage = metadata["rosbag2_bagfile_information"]["storage_identifier"]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    topics = {args.image_topic, args.joint_topic}
    if args.action == "command":
        topics.update((args.arm_topic, args.gripper_topic))
    types = {info.name: get_message(info.type)
             for info in reader.get_all_topics_and_types() if info.name in topics}
    for required in (args.image_topic, args.joint_topic):
        if required not in types:
            raise ValueError(f"Missing required topic: {required}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))

    images = {}
    states = {}
    commands = {name: {} for name in JOINTS}
    drops = Counter()
    while reader.has_next():
        topic, raw, received = reader.read_next()
        msg = deserialize_message(raw, types[topic])
        if topic == args.image_topic:
            stamp = header_time(msg)
            if stamp in images:
                drops["duplicate_image_timestamp"] += 1
            images[stamp] = bytes(msg.data)
        elif topic == args.joint_topic:
            values = dict(zip(msg.name, msg.position))
            if all(name in values and np.isfinite(values[name]) for name in JOINTS):
                states[header_time(msg)] = [values[name] for name in JOINTS]
        elif msg.points:
            names = JOINTS[:4] if topic == args.arm_topic else JOINTS[4:]
            values = dict(zip(msg.joint_names, msg.points[-1].positions))
            for name in names:
                if name in values and np.isfinite(values[name]):
                    commands[name][received] = values[name]
    return images, states, commands, drops


def interpolate(stamp, times, states):
    right = bisect_right(times, stamp)
    if right and times[right - 1] == stamp:
        return states[right - 1], None
    if right == 0 or right == len(times):
        return None, "outside_joint_coverage"
    before, after = times[right - 1], times[right]
    if after - before > NS // 10:
        return None, "joint_gap_over_0.1_s"
    fraction = (stamp - before) / (after - before)
    return states[right - 1] + fraction * (states[right] - states[right - 1]), None


def sample_images(times, fps):
    """Pick the closest available frame in each interval centered on the FPS grid."""
    origin = times[0]
    slots = {}
    for stamp in times:
        scaled = (stamp - origin) * fps
        slot = (scaled + NS // 2) // NS
        distance = abs(scaled - slot * NS)
        if slot not in slots or distance < slots[slot][0]:
            slots[slot] = (distance, stamp)
    return [stamp for _, stamp in slots.values()]


def convert(args):
    images, joint_samples, commands, drops = read_bag(args)
    if not images:
        raise ValueError("No image frames")
    origin = min(images)
    start = origin + round(args.start_s * NS)
    end = origin + round(args.end_s * NS) if args.end_s else max(images)
    times = [stamp for stamp in sorted(images) if start <= stamp <= end]
    drops["outside_time_window"] = len(images) - len(times)
    if not times:
        raise ValueError("No image frames in requested time window")
    selected = sample_images(times, args.fps)
    drops["fps_downsample"] = len(times) - len(selected)
    joint_times = sorted(joint_samples)
    joint_values = np.asarray([joint_samples[stamp] for stamp in joint_times])
    command_times = {name: sorted(values) for name, values in commands.items()}
    output_times, states, actions = [], [], []
    period = round(NS / args.fps)
    args.out.mkdir(parents=True, exist_ok=False)
    rgb_dir = args.out / "rgb"
    rgb_dir.mkdir()
    for stamp in selected:
        if args.action == "next_state" and stamp == selected[-1]:
            drops["last_frame_next_state"] += 1
            continue
        state, reason = interpolate(stamp, joint_times, joint_values)
        if reason:
            drops[reason] += 1
            continue
        if args.action == "next_state":
            action, reason = interpolate(stamp + period, joint_times, joint_values)
            if reason:
                drops[f"next_state_{reason}"] += 1
                continue
        else:
            action = state.copy()
            for index, name in enumerate(JOINTS):
                received = command_times[name]
                right = bisect_right(received, stamp)
                if right:
                    action[index] = commands[name][received[right - 1]]
        try:
            with Image.open(BytesIO(images[stamp])) as compressed:
                rgb = compressed.convert("RGB")
        except (OSError, ValueError, Image.DecompressionBombError):
            drops["image_decode_failed"] += 1
            continue
        rgb.save(rgb_dir / f"{len(output_times):06d}.png")
        output_times.append(stamp)
        states.append(state)
        actions.append(action)

    count = len(output_times)
    env = np.zeros((count, 7), dtype=np.float32)
    env[:, CLASSES.index(args.target_class)] = 1
    t = np.array([(stamp - output_times[0]) / NS for stamp in output_times])
    state = np.asarray(states, dtype=np.float32).reshape(count, len(JOINTS))
    action = np.asarray(actions, dtype=np.float32).reshape(count, len(JOINTS))
    np.savez(args.out / "data.npz", t=t, state=state, action=action, env_state=env)
    reasons = {reason: number for reason, number in drops.items() if number}
    meta = {
        "source": "real",
        "fps": args.fps,
        "target_class": args.target_class,
        "target_xyz_source": "none",
        "action": args.action,
        "action_definition": {
            "next_state": "Joint state interpolated at image header time + 1/fps",
            "command": "Latest received controller target per joint, or current state before a command",
        }[args.action],
        "bag_path": str(args.bag.resolve()),
        "num_frames": count,
        "dropped_frames": sum(reasons.values()),
        "drop_reasons": reasons,
        "frame_gaps": [
            {"after_frame": index, "interval_s": (after - before) / NS,
             "missing_intervals": ((after - before) * args.fps + NS // 2) // NS - 1}
            for index, (before, after) in enumerate(zip(output_times, output_times[1:]))
            if (after - before) * args.fps >= 3 * NS // 2
        ],
        "task": args.task,
    }
    (args.out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n")
    duration = t[-1] if count else 0.0
    print(f"Frames: {count}, duration: {duration:.3f} s, dropped: {sum(reasons.values())} {reasons}")
    if not count:
        raise ValueError("No usable frames")
    for name, low, high in zip(JOINTS, state.min(axis=0), state.max(axis=0)):
        print(f"  {name}: min={low:.6f}, max={high:.6f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--target-class", choices=CLASSES, required=True)
    parser.add_argument("--task", required=True)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--action", choices=("next_state", "command"), default="next_state")
    parser.add_argument("--image-topic", default="/camera/color/image_throttled/compressed")
    parser.add_argument("--joint-topic", default="/joint_states")
    parser.add_argument("--arm-topic", default="/arm_controller/joint_trajectory")
    parser.add_argument("--gripper-topic", default="/gripper_controller/joint_trajectory")
    parser.add_argument("--start-s", type=float, default=0)
    parser.add_argument("--end-s", type=float, default=0, help="0 means through the last image")
    args = parser.parse_args()
    if (not 0 < args.fps <= NS or not np.isfinite([args.start_s, args.end_s]).all()
            or args.start_s < 0 or (args.end_s and args.end_s < args.start_s)):
        parser.error("Expected positive fps and 0 <= start-s <= end-s (or end-s=0)")
    try:
        convert(args)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
