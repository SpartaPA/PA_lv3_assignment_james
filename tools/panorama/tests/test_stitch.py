"""stitch.py 시험: 알려진 파노라마에서 카메라 사진을 만들어 다시 이어 붙이면 원래와 같아야 한다."""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import stitch  # noqa: E402

K = np.array([[605.0, 0, 320], [0, 605.0, 240], [0, 0, 1]])   # D435 컬러 640×480 정도


def T_base_cam(yaw, pitch_down=0.1):
    """정면 yaw·숙임 pitch 로 보는 카메라 (optical: x 오른쪽, y 아래, z 앞)."""
    fwd = np.array([math.cos(pitch_down) * math.cos(yaw), math.cos(pitch_down) * math.sin(yaw), -math.sin(pitch_down)])
    left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    down = np.cross(fwd, -left)
    down = -down if down[2] > 0 else down
    T = np.eye(4)
    T[:3, :3] = np.stack([-left, down, fwd], axis=1)
    T[:3, 3] = [0.1, 0, 0.35]
    return T


def source(width=1024):
    """경도·위도마다 다른 색 (어긋나면 색이 달라짐)."""
    h = width // 2
    lon = np.linspace(0, 255, width, dtype=np.float32)[None, :].repeat(h, 0)
    lat = np.linspace(0, 255, h, dtype=np.float32)[:, None].repeat(width, 1)
    return np.stack([lon, lat, 255 - lon], -1).astype(np.uint8)


def render(src, T):
    """파노라마 src 를 카메라 T 로 본 사진."""
    h, w = 480, 640
    u, v = np.meshgrid(np.arange(w) + 0.0, np.arange(h) + 0.0)
    ray = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1)
    d = ray @ T[:3, :3].T
    d /= np.linalg.norm(d, axis=-1, keepdims=True)
    lon = np.arctan2(d[..., 1], d[..., 0])
    lat = np.arcsin(np.clip(d[..., 2], -1, 1))
    H, W = src.shape[:2]
    mx = ((0.5 - lon / (2 * math.pi)) * W - 0.5).astype(np.float32)
    my = ((0.5 - lat / math.pi) * H - 0.5).astype(np.float32)
    return cv2.remap(src, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)


def test_roundtrip_full_sweep():
    src = source()
    # lv3.sh pano 촬영 각도: joint1 ±153° (overview_scan JOINT1_LIMIT 2.677 rad) 13 장. 640×480 수평 시야 약 56° 라
    # ±150° 로는 뒤쪽 약 4° 가 비었다 → 한계까지
    yaws = list(np.linspace(-2.67, 2.67, 13))
    shots = [(render(src, T_base_cam(y)), T_base_cam(y)) for y in yaws]
    pano, covered = stitch.stitch(shots, K, width=1024)
    h = covered.shape[0]
    assert covered[h // 2].all(), '가운데 줄(수평)이 360° 다 찍혀야 함'
    inner = covered.copy()
    inner[:, :3] = inner[:, -3:] = False                       # 경도 ±180° 이음 (색이 0↔255 로 끊김) 제외
    err = np.abs(pano.astype(int) - src.astype(int))[inner].mean()
    assert err < 3.0, err


def test_direction_convention():
    """정면(yaw 0) 사진은 가운데, 왼쪽(yaw +90°) 사진은 왼쪽 1/4 에 놓인다."""
    white = np.full((480, 640, 3), 255, np.uint8)
    for yaw, col in ((0.0, 0.5), (math.pi / 2, 0.25)):
        _, cov = stitch.stitch([(white, T_base_cam(yaw))], K, width=512)
        cols = np.where(cov[cov.shape[0] // 2])[0]
        assert abs(cols.mean() / 512 - col) < 0.02, (yaw, cols.mean())
