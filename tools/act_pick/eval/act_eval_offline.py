#!/usr/bin/env python3
"""Offline ACT eval (act venv). Usage: act_eval_offline.py --ckpt <.../pretrained_model>
Per eval episode: every 5 frames predict chunk; compare first 10 predicted steps vs real state[i+1..i+10,:4]
(rad MAE per joint), versus hold-current-pose baseline. Also open-loop: chunks (real obs every chunk_size frames)
concatenated from frame 0; final predicted pose vs real final state."""
import argparse, os, sys, json
os.environ.setdefault("HF_HUB_OFFLINE", "1")
import numpy as np, torch
from PIL import Image
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors

IMG = "observation.images.wrist"
H, W = 240, 320
ROOT = os.environ.get("RECYCLE_VLA", os.path.expanduser("~/waffle_ex/recycle_vla"))
EVAL = f"{ROOT}/data/lerobot/v1_eval.txt"

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--ckpt", required=True)
    p.add_argument("--device", default="cuda")
    p.add_argument("--json", action="store_true")
    a = p.parse_args()
    real_out = sys.stdout; sys.stdout = sys.stderr
    policy = ACTPolicy.from_pretrained(a.ckpt).to(a.device).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)
    cs = policy.config.chunk_size

    def predict(ep, i, d):
        img = Image.open(f"{ep}/rgb/{i:06d}.png").convert("RGB").resize((W, H), Image.BILINEAR)
        x = torch.from_numpy(np.asarray(img, dtype=np.float32) / 255.0).permute(2, 0, 1)
        st = d["state"][i].astype(np.float32).copy(); st[4] = 0.0
        obs = {IMG: x, "observation.state": torch.tensor(st),
               "observation.environment_state": torch.tensor(d["env_state"][i], dtype=torch.float32)}
        with torch.no_grad():
            c = post(policy.predict_action_chunk(pre(obs)))
        return c.squeeze(0).float().cpu().numpy()

    eps = [l.strip() for l in open(EVAL) if l.strip()]
    res = {}
    for e in eps:
        ep = f"{ROOT}/{e}"
        d = np.load(f"{ep}/data.npz"); S = d["state"][:, :4]; T = len(S)
        policy.reset()
        m_pred, m_hold = [], []
        for i in range(0, T - 10, 5):
            c = predict(ep, i, d)
            m_pred.append(np.abs(c[:10] - S[i + 1:i + 11]).mean(0))
            m_hold.append(np.abs(S[i][None] - S[i + 1:i + 11]).mean(0))
        traj = []
        for i in range(0, T, cs):
            traj.append(predict(ep, i, d))
        traj = np.concatenate(traj)[:T]
        last_pred = traj[-1]; ol = np.abs(last_pred - S[-1]); ol_hold = np.abs(S[0] - S[-1])
        res[os.path.basename(ep)] = dict(T=T, pred=np.mean(m_pred, 0), hold=np.mean(m_hold, 0), ol=ol, ol_hold=ol_hold)
    sys.stdout = real_out
    print(f"ckpt: {a.ckpt}  chunk_size={cs}")
    print("| episode | T | 10step MAE pred (j1..j4, mean) | 10step MAE hold (j1..j4, mean) | final-pose err open-loop (j1..j4, mean) | final-pose err hold-start (j1..j4, mean) |")
    print("|---|---|---|---|---|---|")
    f = lambda v: "[" + ", ".join(f"{x:.3f}" for x in v) + f"] {np.mean(v):.3f}"
    for k, r in res.items():
        print(f"| {k} | {r['T']} | {f(r['pred'])} | {f(r['hold'])} | {f(r['ol'])} | {f(r['ol_hold'])} |")
    P = np.mean([r['pred'] for r in res.values()], 0); Hh = np.mean([r['hold'] for r in res.values()], 0)
    O = np.mean([r['ol'] for r in res.values()], 0); OH = np.mean([r['ol_hold'] for r in res.values()], 0)
    print(f"| MEAN | - | {f(P)} | {f(Hh)} | {f(O)} | {f(OH)} |")
    print(f"SUMMARY pred10={np.mean(P):.4f} hold10={np.mean(Hh):.4f} openloop_final={np.mean(O):.4f} hold_final={np.mean(OH):.4f}")

if __name__ == "__main__":
    main()
