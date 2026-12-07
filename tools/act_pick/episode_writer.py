"""Write an episode recorded inside act_runner (2026-12-05) in the same format as data_tools/bag_to_episode.py
(rgb/NNNNNN.png + data.npz {t, state, action, env_state} + meta.json), so episodes_to_lerobot.py takes it as is.

act_runner keeps the colour frames and joint states it already receives (header stamps, robot clocks) instead of
running a second subscriber (ros2 bag): the Wi-Fi link has no room for the camera stream twice.
Action = joint state 1/fps after the frame (bag_to_episode --action next_state)."""
import json
from io import BytesIO
from pathlib import Path

import numpy as np

NS = 1_000_000_000
CLASSES = ("can", "pet", "carton")


def _sample(times, fps):
    origin, slots = times[0], {}
    for stamp in times:
        scaled = (stamp - origin) * fps
        slot = (scaled + NS // 2) // NS
        dist = abs(scaled - slot * NS)
        if slot not in slots or dist < slots[slot][0]:
            slots[slot] = (dist, stamp)
    return sorted(stamp for _, stamp in slots.values())


def _interp(stamp, times, values):
    i = int(np.searchsorted(times, stamp, side="right"))
    if i and times[i - 1] == stamp:
        return values[i - 1]
    if i == 0 or i == len(times):
        return None
    t0, t1 = times[i - 1], times[i]
    if t1 - t0 > NS // 10:
        return None
    f = (stamp - t0) / (t1 - t0)
    return values[i - 1] + f * (values[i] - values[i - 1])


def write(images, joints, out, target_class, task, fps=10, extra=None):
    """images: {stamp_ns: jpeg bytes}; joints: {stamp_ns: [j1..j4, gripper]} (this robot's frame)."""
    from PIL import Image
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    (out / "rgb").mkdir()
    jt = np.array(sorted(joints), dtype=np.int64)
    jv = np.array([joints[t] for t in jt], dtype=float)
    sel = _sample(sorted(images), fps)
    period = NS // fps
    ts, states, actions, drops = [], [], [], 0
    for stamp in sel[:-1]:
        s = _interp(stamp, jt, jv)
        a = _interp(stamp + period, jt, jv)
        if s is None or a is None:
            drops += 1
            continue
        try:
            with Image.open(BytesIO(images[stamp])) as im:
                rgb = im.convert("RGB")
        except Exception:
            drops += 1
            continue
        rgb.save(out / "rgb" / f"{len(ts):06d}.png")
        ts.append(stamp)
        states.append(s)
        actions.append(a)
    n = len(ts)
    env = np.zeros((n, 7), dtype=np.float32)
    env[:, CLASSES.index(target_class)] = 1
    t = np.array([(s - ts[0]) / NS for s in ts]) if n else np.zeros(0)
    np.savez(out / "data.npz", t=t, state=np.asarray(states, np.float32).reshape(n, 5),
             action=np.asarray(actions, np.float32).reshape(n, 5), env_state=env)
    meta = {"source": "real", "fps": fps, "target_class": target_class, "target_xyz_source": "none",
            "action": "next_state", "action_definition": "Joint state interpolated at image header time + 1/fps",
            "recorder": "act_runner --record-episode", "num_frames": n, "dropped_frames": drops, "task": task}
    meta.update(extra or {})
    (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2, default=float) + "\n")
    return n, drops
