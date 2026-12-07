"""Floor textures for the ACT data scene (sim/scenarios/act_data.json): randomised every episode.
carpet_*: tiles cut from a real papimon wrist image of the test-room carpet (2026-12-04), recoloured;
the rest are procedural (noise, wood-like stripes, tiles) so the policy does not rely on one floor.
  python3 sim/assets/floor/make_floors.py <real wrist jpg>   -> sim/assets/floor/floor_*.png
"""
import sys
from pathlib import Path

import cv2
import numpy as np

out = Path(__file__).resolve().parent
rng = np.random.default_rng(0)
S = 512


def tile(patch):
    """mirror-tile a patch to S x S (no hard seams)."""
    p = np.concatenate([patch, patch[:, ::-1]], 1)
    p = np.concatenate([p, p[::-1]], 0)
    reps = (S // p.shape[0] + 1, S // p.shape[1] + 1, 1)
    return np.tile(p, reps)[:S, :S]


def shift(img, gain, tint):
    return np.clip(img.astype(float) * gain + np.array(tint), 0, 255).astype(np.uint8)


real = cv2.imread(sys.argv[1])
patch = real[5:105, 20:240]  # carpet only (top left of the carry-pose view, no overlay)
carpet = tile(patch)
cv2.imwrite(str(out / "floor_carpet_real.png"), carpet)
for i, (g, t) in enumerate([(0.8, (0, 0, 0)), (1.15, (0, 0, 0)), (1.0, (12, 0, -8)), (0.9, (-6, 4, 10))]):
    cv2.imwrite(str(out / f"floor_carpet_{i}.png"), shift(carpet, g, t))
for i in range(3):  # fine grey/beige noise
    base = rng.uniform(90, 200)
    col = np.array([base, base * rng.uniform(0.9, 1.1), base * rng.uniform(0.85, 1.15)])
    n = rng.normal(0, rng.uniform(8, 25), (S // 4, S // 4, 1))
    n = cv2.resize(n, (S, S), interpolation=cv2.INTER_CUBIC)[..., None]
    cv2.imwrite(str(out / f"floor_noise_{i}.png"), np.clip(col + n + rng.normal(0, 6, (S, S, 3)), 0, 255).astype(np.uint8))
for i in range(2):  # wood-like stripes
    y = np.arange(S)[:, None] + 8 * np.sin(np.arange(S)[None, :] / rng.uniform(20, 60))
    v = 0.5 + 0.5 * np.sin(y / rng.uniform(6, 14))
    col = np.array([40, 90, 140]) * (0.7 + 0.3 * v[..., None]) * rng.uniform(0.8, 1.2)
    cv2.imwrite(str(out / f"floor_wood_{i}.png"), np.clip(col + rng.normal(0, 5, (S, S, 3)), 0, 255).astype(np.uint8))
t = np.full((S, S, 3), 205, np.uint8)  # light tiles with grout
t[::128, :] = t[:, ::128] = 150
cv2.imwrite(str(out / "floor_tiles_0.png"), cv2.GaussianBlur(t, (3, 3), 0))
print(sorted(p.name for p in out.glob("floor_*.png")))
