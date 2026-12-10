#!/usr/bin/env python3
"""ACT inference server (run with the act_test venv). JSON lines on stdin/stdout. (2026-12-03)

  ~/waffle_ex/act_test/.venv/bin/python act_server.py --ckpt <.../checkpoints/NNNNNN/pretrained_model>

request : {"jpeg_b64": "...", "state": [j1,j2,j3,j4,gripper], "env": [7 floats]}
response: {"chunk": [[j1,j2,j3,j4], ...] (chunk_size rows, unnormalized rad), "ms": float}
first line printed: {"ready": true, "chunk_size": N}
"""
import argparse
import base64
import io
import json
import os
import sys
import time

os.environ.setdefault("HF_HUB_OFFLINE", "1")

import numpy as np
import torch
from PIL import Image
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors

IMG = "observation.images.wrist"
H, W = 240, 320  # training image size (episodes_to_lerobot default)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--ckpt", required=True)
    p.add_argument("--device", default="cuda")
    a = p.parse_args()
    out = sys.stdout
    sys.stdout = sys.stderr  # keep library prints (e.g. "Loading weights") off the JSON channel
    policy = ACTPolicy.from_pretrained(a.ckpt)
    policy.to(a.device).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)
    out.write(json.dumps({"ready": True, "chunk_size": policy.config.chunk_size}) + "\n")
    out.flush()
    for line in sys.stdin:
        t0 = time.perf_counter()
        try:
            req = json.loads(line)
            img = Image.open(io.BytesIO(base64.b64decode(req["jpeg_b64"]))).convert("RGB").resize((W, H), Image.BILINEAR)
            x = torch.from_numpy(np.asarray(img, dtype=np.float32) / 255.0).permute(2, 0, 1)  # CHW, 0..1
            obs = {IMG: x,
                   "observation.state": torch.tensor(req["state"], dtype=torch.float32),
                   "observation.environment_state": torch.tensor(req["env"], dtype=torch.float32)}
            batch = pre(obs)
            with torch.no_grad():
                chunk = policy.predict_action_chunk(batch)          # (1, chunk, 4) normalized
                chunk = post(chunk)                                  # unnormalize
            chunk = chunk.squeeze(0).detach().float().cpu().numpy()
            resp = {"chunk": chunk.tolist(), "ms": (time.perf_counter() - t0) * 1000}
        except Exception as exc:  # keep serving
            resp = {"error": f"{type(exc).__name__}: {exc}"}
        out.write(json.dumps(resp) + "\n")
        out.flush()


if __name__ == "__main__":
    main()
