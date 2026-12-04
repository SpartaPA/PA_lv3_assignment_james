#!/usr/bin/env python3
"""ACT prediction vs human demo video for one recorded episode (act_test venv). (2026-12-04)

Left: real wrist camera. Right: joint1..4 over time — grey = what the human did, colored = ACT's 2 s prediction
made from the current frame (state gripper=0, same as training), white line = now.
  ~/waffle_ex/act_test/.venv/bin/python act_viz_video.py <episode dir> --ckpt <pretrained_model> --out x.mp4
"""
import argparse
import glob
import os
import subprocess
import tempfile

os.environ.setdefault("HF_HUB_OFFLINE", "1")
import cv2
import numpy as np
import torch
from PIL import Image
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors

COLORS = [(80, 180, 255), (120, 230, 120), (255, 160, 80), (230, 120, 230)]  # BGR per joint
NAMES = ["joint1", "joint2", "joint3", "joint4"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("episode")
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    d = np.load(os.path.join(a.episode, "data.npz"))
    t, state, env = d["t"], d["state"], d["env_state"]
    frames = sorted(glob.glob(os.path.join(a.episode, "rgb", "*.png")))
    n = min(len(frames), len(t))

    policy = ACTPolicy.from_pretrained(a.ckpt).to("cuda").eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)
    preds = []
    for i in range(n):
        img = Image.open(frames[i]).convert("RGB").resize((320, 240), Image.BILINEAR)
        x = torch.from_numpy(np.asarray(img, np.float32) / 255.0).permute(2, 0, 1)
        s = state[i].astype(np.float32).copy()
        s[4] = 0.0
        batch = pre({"observation.images.wrist": x, "observation.state": torch.from_numpy(s),
                     "observation.environment_state": torch.from_numpy(env[i].astype(np.float32))})
        with torch.no_grad():
            preds.append(post(policy.predict_action_chunk(batch)).squeeze(0).float().cpu().numpy())
    preds = np.array(preds)  # n x chunk x 4
    chunk = preds.shape[1]

    W, H = 1280, 480
    pw, ph = 640, H // 4
    tmax = t[n - 1] + chunk * 0.1
    lo = np.minimum(state[:n, :4].min(0), preds[..., :].reshape(-1, 4).min(0)) - 0.1
    hi = np.maximum(state[:n, :4].max(0), preds[..., :].reshape(-1, 4).max(0)) + 0.1

    def px(tt, v, j):
        x = 640 + 50 + int((tt / tmax) * (pw - 60))
        y = j * ph + 10 + int((1 - (v - lo[j]) / (hi[j] - lo[j])) * (ph - 20))
        return x, y

    tmp = tempfile.mkdtemp(prefix="actviz_")
    err = np.abs(preds[:, 0, :] - state[:n, :4]).mean()
    for i in range(n):
        canvas = np.zeros((H, W, 3), np.uint8)
        img = cv2.imread(frames[i])
        canvas[:, :640] = cv2.resize(img, (640, 480))
        cv2.putText(canvas, f"{os.path.basename(a.episode)}  t={t[i]:.1f}s", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        for j in range(4):
            cv2.putText(canvas, NAMES[j], (645, j * ph + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLORS[j], 1)
            cv2.line(canvas, (640, (j + 1) * ph), (W, (j + 1) * ph), (60, 60, 60), 1)
            pts = np.array([px(t[k], state[k, j], j) for k in range(n)], np.int32)
            cv2.polylines(canvas, [pts], False, (150, 150, 150), 2)  # human demo
            fut = np.array([px(t[i] + (k + 1) * 0.1, preds[i, k, j], j) for k in range(chunk)], np.int32)
            cv2.polylines(canvas, [fut], False, COLORS[j], 2)  # ACT prediction from this frame
        xnow = px(t[i], 0, 0)[0]
        cv2.line(canvas, (xnow, 0), (xnow, H), (255, 255, 255), 1)
        cv2.putText(canvas, "grey: human   color: ACT next 2 s", (660, H - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
        cv2.imwrite(os.path.join(tmp, f"{i:05d}.png"), canvas)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "10", "-i", os.path.join(tmp, "%05d.png"),
                    "-pix_fmt", "yuv420p", "-vcodec", "libx264", a.out], check=True)
    print(f"{a.out}: {n} frames, mean |first-step pred - state| {err:.3f} rad")


if __name__ == "__main__":
    main()
