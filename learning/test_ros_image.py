"""ros_image.py 검사 — 압축 영상 디코드가 raw 경로와 같은 RGB 순서·크기를 내는지 (ROS 불필요).

  python3 -m pytest -q learning/test_ros_image.py

realsense 의 /camera/color/image_raw/compressed 는 compressed_image_transport 가 bgr8 로 바꿔 cv::imencode 한 JPEG 다.
cv2 가 있으면 그 과정을 그대로 흉내 내고, 없으면 PIL 로 같은 표준 JPEG 를 만든다.
"""
import io
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image as PILImage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ros_image import compressed_rgb, raw_rgb  # noqa: E402

H, W = 48, 64
# 넓은 단색 띠 (JPEG 손실이 작다): 빨강·초록·파랑·노랑 — 채널이 뒤바뀌면 빨강↔파랑이 크게 틀린다
COLORS = [(220, 30, 30), (30, 200, 40), (30, 40, 220), (230, 210, 30)]


def scene():
    rgb = np.zeros((H, W, 3), np.uint8)
    for i, c in enumerate(COLORS):
        rgb[:, i * W // 4:(i + 1) * W // 4] = c
    return rgb


def raw_msg(rgb, encoding, pad=0):
    data = rgb if encoding == 'rgb8' else rgb[:, :, ::-1]
    step = W * 3 + pad
    buf = np.zeros((H, step), np.uint8)
    buf[:, :W * 3] = data.reshape(H, W * 3)
    return SimpleNamespace(encoding=encoding, height=H, width=W, step=step, data=buf.tobytes())


def jpeg_msg(rgb, quality=90):
    try:
        import cv2  # compressed_image_transport 와 같은 경로: bgr8 → cv::imencode
        ok, enc = cv2.imencode('.jpg', np.ascontiguousarray(rgb[:, :, ::-1]), [cv2.IMWRITE_JPEG_QUALITY, quality])
        assert ok
        data = enc.tobytes()
    except ImportError:
        out = io.BytesIO()
        PILImage.fromarray(rgb).save(out, format='JPEG', quality=quality)
        data = out.getvalue()
    return SimpleNamespace(format='rgb8; jpeg compressed bgr8', data=data)


def band_means(rgb):
    # 띠 경계의 JPEG 번짐을 피하려고 각 띠 가운데만 평균
    q = W // 4
    return np.array([rgb[:, i * q + 4:(i + 1) * q - 4].reshape(-1, 3).mean(0) for i in range(4)])


@pytest.mark.parametrize('encoding', ['rgb8', 'bgr8'])
def test_raw_paths_give_rgb(encoding):
    rgb = scene()
    assert np.array_equal(raw_rgb(raw_msg(rgb, encoding, pad=4)), rgb)


def test_compressed_matches_raw_rgb_order_and_size():
    rgb = scene()
    raw = raw_rgb(raw_msg(rgb, 'bgr8'))
    dec = compressed_rgb(jpeg_msg(rgb))
    assert dec.shape == raw.shape == (H, W, 3) and dec.dtype == np.uint8
    means = band_means(dec)
    assert np.abs(means - band_means(raw)).max() < 8          # 같은 색 (JPEG 손실만)
    assert np.abs(means - band_means(raw[:, :, ::-1])).max() > 100   # 채널 뒤집힘이면 크게 틀림
    # 정책에 넣는 PIL 영상도 같은 크기·모드
    img = PILImage.fromarray(dec)
    assert img.size == (W, H) and img.mode == 'RGB'


def test_compressed_png_and_rejects():
    rgb = scene()
    out = io.BytesIO()
    PILImage.fromarray(rgb).save(out, format='PNG')
    assert np.array_equal(compressed_rgb(SimpleNamespace(format='rgb8; png compressed bgr8', data=out.getvalue())), rgb)
    with pytest.raises(ValueError):
        compressed_rgb(SimpleNamespace(format='16UC1; compressedDepth png', data=out.getvalue()))
    with pytest.raises(ValueError):
        compressed_rgb(SimpleNamespace(format='h264', data=b''))
    with pytest.raises(ValueError):
        raw_rgb(SimpleNamespace(encoding='mono8', height=H, width=W, step=W, data=bytes(H * W)))
