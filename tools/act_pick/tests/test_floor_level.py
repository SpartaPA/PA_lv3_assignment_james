"""ik_finish.floor_level: 팔 FK 의 카메라 기울기가 틀려도 깊이 사진의 바닥으로 바로잡는다 (12-13 pa3 재현, ROS 없이).

실물: Lens 위치(바닥 시선)가 거리에 비례해 짧았다 (0.6 m 7~10 cm, 1.3 m 24~28 cm), 바닥 기울기 실측 -4.9~-6.4°.
합성 장면: 진짜 카메라는 FK 보다 5° 더(또는 덜) 숙였고, 1 m 앞에 캔이 서 있다.
  python3 tests/test_floor_level.py   (pytest 로도 돈다)
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ik_finish as ikf  # noqa: E402

K = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]
CAN = np.array([1.0, 0.1])  # 캔 축 (x, y), 반지름 0.033, 키 0.12
RADIUS, TALL = 0.033, 0.12


def camera(height, pitch_down):
    """odom 원점 위 height 에서 +x 를 보며 pitch_down 만큼 숙인 광학 좌표계 → 4x4 (odom ← 광학)"""
    c, s = math.cos(pitch_down), math.sin(pitch_down)
    z = np.array([c, 0.0, -s])
    x = np.array([0.0, -1.0, 0.0])
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, np.cross(z, x), z])
    T[:3, 3] = [0.0, 0.0, height]
    return T


def render(T, transparent=False):
    """진짜 자세 T 로 본 깊이 사진(광학축 깊이 m)과 캔 상자"""
    V, U = np.mgrid[0:480, 0:640].astype(float)
    rays = np.stack([(U - K[2]) / K[0], (V - K[5]) / K[4], np.ones_like(U)], -1) @ T[:3, :3].T
    o = T[:3, 3]
    s_floor = np.where(rays[..., 2] < -1e-6, -o[2] / np.minimum(rays[..., 2], -1e-6), np.inf)
    # 세운 원기둥: (o + s r - c)_xy 의 길이 = RADIUS 의 가까운 근, 높이 0..TALL
    dxy, rxy = o[:2] - CAN, rays[..., :2]
    a = (rxy ** 2).sum(-1)
    b = 2 * (rxy @ dxy)
    disc = b * b - 4 * a * (dxy @ dxy - RADIUS ** 2)
    s_can = np.where(disc > 0, (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a + 1e-12), np.inf)
    zc = o[2] + s_can * rays[..., 2]
    hit = np.isfinite(s_can) & (s_can > 0) & (zc >= 0) & (zc <= TALL)
    vs, us = np.nonzero(hit)
    box = [us.min(), vs.min(), us.max(), vs.max()]
    s = s_floor if transparent else np.where(hit, np.minimum(s_can, s_floor), s_floor)
    d = np.where(np.isfinite(s), s, 0.0)  # 광학축 성분 = 1 이라 s 가 곧 깊이
    return d, box


def ray_center(T, box, half_depth=0.02):
    """act_pick_server.box_to_object 와 같은 바닥 시선 (상자 아래 가운데 → 바닥 + half_depth)"""
    ray = T[:3, :3] @ np.array([((box[0] + box[2]) / 2 - K[2]) / K[0], (box[3] - K[5]) / K[4], 1.0])
    p = T[:3, 3] + (-T[2, 3] / ray[2]) * ray
    h = p[:2] - T[:2, 3]
    return p[:2] + h / np.linalg.norm(h) * half_depth


def check(err_deg):
    true_T = camera(0.30, math.radians(25))
    fk_T = camera(0.30, math.radians(25 - err_deg))  # 팔 FK 가 믿는 자세
    d, box = render(true_T)
    old = np.linalg.norm(ray_center(fk_T, box) - CAN)
    assert old > 0.05, f"재현 실패: 예전 방식 오차 {old:.3f} m (5° 틀어지면 커야 함)"
    lv = ikf.floor_level(d, K, fk_T, [box])
    assert lv is not None
    T2, tilt, n = lv
    assert abs(tilt - abs(err_deg)) < 0.5, tilt
    xy, top, npts = ikf.localize(d, K, T2, box, radius=RADIUS)
    assert np.linalg.norm(xy - CAN) < 0.02, (xy, CAN)
    assert abs(top - TALL) < 0.02, top
    assert np.linalg.norm(ray_center(T2, box, RADIUS) - CAN) < 0.03  # 깊이 없는 물체의 대체 (보정된 바닥 시선)
    # 투명 병: 상자 안 깊이가 바닥까지 뚫림 → 깊이 위치 없음, 보정된 바닥 시선은 맞다
    d_t, _ = render(true_T, transparent=True)
    T3, _, _ = ikf.floor_level(d_t, K, fk_T, [box])
    assert ikf.localize(d_t, K, T3, box, radius=RADIUS) is None
    assert np.linalg.norm(ray_center(T3, box, RADIUS) - CAN) < 0.03
    return old, float(np.linalg.norm(xy - CAN))


def test_floor_level_fixes_pitch_error():
    for e in (5.0, -5.0, 3.0):
        check(e)


def test_no_floor_gives_none():
    assert ikf.floor_level(np.zeros((480, 640)), K, camera(0.3, 0.4)) is None


if __name__ == "__main__":
    for e in (5.0, -5.0, 3.0):
        old, new = check(e)
        print(f"FK {e:+.0f}° 틀림: 바닥 시선 오차 {old * 100:.1f} cm → 깊이+바닥 보정 {new * 100:.1f} cm")
    test_no_floor_gives_none()
    print("ok")
