"""Buffer a real robot pick and publish one episode for human review.

Runner integration (including when invoked by pickd):

1. After calibration, before the first motion, construct the recorder for this
   execution. Sample the first synchronized wrist frame and joint state at rest.
2. Feed fresh, matched camera and feedback samples from the stream/spin tick,
   including while waiting for trajectory execution and lift. Use camera times
   in seconds from a single clock. The recorder samples on a 10 Hz grid. Attach
   the Lens axis from the first saved frame (for example by using the same
   initial wrist image for Lens and the first sample).
3. Immediately after the lift settles, feed the latest matched sample and call
   stop(), before any movement along the return/carry path.
4. In the runner's finally block, finish with its actual status, then print
   the published path to stdout for pickloop (also for early HOLDs).

    recorder = RunRecorder(command, cls, closed_raw=closed, open_sign=sign)
    # On each matched sample, including at rest and during lift:
    recorder.sample(image_stamp_s, wrist_png_or_jpeg, arm_joints, gripper_raw)
    # Once Lens has processed the first saved image:
    recorder.set_mask_axis(first_frame_axis)
    # At the end of lift, before return:
    recorder.stop()
    # In finally:
    episode = recorder.finish(status)
    print(f"REAL_AUTO_EPISODE: {episode}", flush=True)

Call from one thread. Supply measured joints in the reassembled joint1 frame.
A HOLD with no usable samples is published with zero frames for review.
"""

from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from io import BytesIO
import json
import math
import os
from pathlib import Path
from uuid import uuid4

import numpy as np
from PIL import Image

# 2026-12-07: $REAL_AUTO_DIR, else pa22 laptop layout (../recycle_vla), else ~/act_pick_data/real_auto
DEFAULT_ROOT = Path(os.environ["REAL_AUTO_DIR"]) if os.environ.get("REAL_AUTO_DIR") else (
    Path(__file__).resolve().parents[1] / "recycle_vla/data/real_auto"
    if (Path(__file__).resolve().parents[1] / "recycle_vla").is_dir() else Path.home() / "act_pick_data/real_auto")
CLASSES = ("can", "pet", "carton")
ANY_CLASS = "any"
FPS = 10
JOINT1_FRAME = "reassembled_20261204"


class RunRecorder:
    def __init__(self, task, target_class, *, closed_raw, open_sign, root=DEFAULT_ROOT):
        if not task.strip() or (target_class not in CLASSES and target_class != ANY_CLASS):
            raise ValueError("Expected a command and target class can, pet, carton, or any")
        if open_sign not in (-1, 1) or not math.isfinite(closed_raw):
            raise ValueError("Expected calibrated closed_raw and open_sign")
        self.started = datetime.now().astimezone()
        name = self.started.strftime("%Y%m%dT%H%M%S_%f")
        self.path = Path(root).resolve() / f"{name}_{uuid4().hex[:8]}_{target_class}"
        self.task = task
        self.target_class = target_class
        self.closed_raw = float(closed_raw)
        self.open_sign = int(open_sign)
        self.mask_axis = None
        self._samples = []
        self._next_slot = 0
        self._stopped = False
        self._finished = False

    def set_mask_axis(self, axis):
        if self._finished:
            raise RuntimeError("Episode already saved")
        values = np.asarray(axis, dtype=np.float32)
        if values.shape != (5,) or not np.isfinite(values).all():
            raise ValueError("Expected five finite mask-axis values")
        self.mask_axis = values.tolist()

    def sample(self, stamp, wrist, joints, gripper_raw):
        """Accept compressed image bytes, a PIL image, or an RGB uint8 array."""
        if self._stopped:
            return False
        stamp = float(stamp)
        if not math.isfinite(stamp):
            raise ValueError("Expected a finite frame timestamp")
        elapsed = stamp - self._samples[0][0] if self._samples else 0.0
        slot = math.floor(elapsed * FPS + 1e-8)
        if slot < self._next_slot:
            return False
        state = np.asarray([*joints, gripper_raw], dtype=np.float32)
        if state.shape != (5,) or not np.isfinite(state).all():
            raise ValueError("Expected four arm joints and a finite raw gripper position")
        if isinstance(wrist, (bytes, bytearray, memoryview)):
            payload = bytes(wrist)
        elif isinstance(wrist, Image.Image):
            payload = wrist.convert("RGB")
        else:
            payload = Image.fromarray(wrist).convert("RGB")
        self._samples.append((stamp, state, payload))
        self._next_slot = slot + 1
        return True

    def stop(self):
        self._stopped = True

    def finish(self, status, *, sweep_results=(), retry_count=0, act_mask_axis=None, retry_path=()):
        """Publish atomically and return the final episode path."""
        if self._finished:
            return self.path
        self.stop()
        count = len(self._samples)
        t = np.array([stamp for stamp, _, _ in self._samples], dtype=np.float64)
        state = np.asarray([state for _, state, _ in self._samples], dtype=np.float32).reshape(count, 5)
        action = state.copy()
        action[:-1] = state[1:]
        env = np.zeros((count, 7), dtype=np.float32)
        if self.target_class in CLASSES:
            env[:, CLASSES.index(self.target_class)] = 1

        self.path.parent.mkdir(parents=True, exist_ok=True)
        staging = self.path.with_name(f".{self.path.name}.{uuid4().hex}.partial")
        rgb_dir = staging / "rgb"
        rgb_dir.mkdir(parents=True)
        def _save_frame(item):
            index, (_, _, frame) = item
            path = rgb_dir / f"{index:06d}.png"
            if isinstance(frame, bytes):
                with Image.open(BytesIO(frame)) as source:
                    source.convert("RGB").save(path, compress_level=1)
            else:
                frame.save(path, compress_level=1)

        if count <= 8:
            for item in enumerate(self._samples):
                _save_frame(item)
        else:
            workers = min(8, os.cpu_count() or 4)
            with ThreadPoolExecutor(max_workers=workers) as pool:
                list(pool.map(_save_frame, enumerate(self._samples)))
        if count:
            t -= t[0]
        np.savez(staging / "data_raw_gripper.npz", t=t, state=state, action=action, env_state=env)
        if count:
            baseline = state[0, 4]
            state[:, 4] = self.open_sign * (state[:, 4] - baseline)
            action[:, 4] = self.open_sign * (action[:, 4] - baseline)
        np.savez(staging / "data.npz", t=t, state=state, action=action, env_state=env)
        meta = {
            "task": self.task,
            "target_class": self.target_class,
            "status": status,
            "started_at": self.started.isoformat(),
            "gripper_closed_raw": self.closed_raw,
            "gripper_open_sign": self.open_sign,
            "gripper_note": "open_sign * (raw - first frame raw)",
            "joint1_frame": JOINT1_FRAME,
            "source": "autonomous",
            "label": None,
            "mask_axis": self.mask_axis,
            "act_mask_axis": act_mask_axis,
            "sweep_results": list(sweep_results),
            "retry_count": retry_count,
            "retry_path": list(retry_path),
            "fps": FPS,
            "num_frames": count,
            "target_xyz_source": "none",
            "action": "next_state",
            "action_definition": "Next recorded state; final action repeats final state",
        }
        (staging / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n",
                                           encoding="utf-8")
        staging.rename(self.path)
        self._finished = True
        self._samples.clear()
        return self.path
