"""amcl_refine.refine 이 알려진 어긋남(yaw 3°, x -5 cm, y +4 cm)을 되돌리는지."""
import math
import numpy as np
from scipy.spatial import cKDTree
from recycle_navigation.amcl_refine import refine, score


def test_refine_recovers_offset():
    # 3x2 m 방 벽 (5 cm 격자) + 안쪽 기둥 (대칭 깨기)
    w = [(x, y) for x in np.arange(-1.5, 1.51, 0.05) for y in (-1.0, 1.0)]
    w += [(x, y) for y in np.arange(-1.0, 1.01, 0.05) for x in (-1.5, 1.5)]
    w += [(0.6 + dx, 0.3 + dy) for dx in (0, 0.05, 0.1) for dy in (0, 0.05, 0.1)]
    tree = cKDTree(np.array(w))
    true = (0.1, -0.2, 0.3)
    pts = np.array(w)
    c, s = math.cos(true[2]), math.sin(true[2])
    rel = pts - true[:2]
    px, py = rel[:, 0] * c + rel[:, 1] * s, -rel[:, 0] * s + rel[:, 1] * c  # 벽을 로봇 기준으로
    guess = (true[0] - 0.05, true[1] + 0.04, true[2] + math.radians(3))
    s0, s1, p, _ = refine(tree, px, py, guess)
    assert s1 > s0 and s1 > 0.95, (s0, s1)
    assert math.hypot(p[0] - true[0], p[1] - true[1]) < 0.02 and abs(p[2] - true[2]) < math.radians(0.6), p
    assert score(tree, px, py, *true) > 0.99
