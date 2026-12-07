"""Mask center-axis feature shared by real (Lens-0 mask) and sim (projected silhouette) labels. 2026-12-06.

mask_axis = [cx/640, cy/480, e*cos2t, e*sin2t, L]; t = major-axis angle in the image (x right, y down),
e = 1 - sqrt(l2/l1) (0 round .. 1 thin), L = 4*sqrt(l1)/480. Invalid (< 50 px) = INVALID_AXIS.
"""
import numpy as np

W, H = 640, 480
MIN_PX = 50
INVALID_AXIS = [-1.0, -1.0, 0.0, 0.0, -1.0]


def mask_to_axis(mask):
    mask = np.asarray(mask, dtype=bool)
    if mask.shape != (H, W):
        raise ValueError(f"mask shape {mask.shape}, expected {(H, W)}")
    ys, xs = np.nonzero(mask)
    if xs.size < MIN_PX:
        return list(INVALID_AXIS)
    pts = np.stack([xs, ys], axis=1).astype(np.float64)
    cx, cy = pts.mean(axis=0)
    cov = np.cov(pts, rowvar=False)
    vals, vecs = np.linalg.eigh(cov)  # ascending
    l2, l1 = max(vals[0], 0.0), max(vals[1], 1e-12)
    vx, vy = vecs[:, 1]
    t = np.arctan2(vy, vx)
    e = 1.0 - np.sqrt(l2 / l1)
    return [float(cx / W), float(cy / H), float(e * np.cos(2 * t)), float(e * np.sin(2 * t)),
            float(4.0 * np.sqrt(l1) / H)]
