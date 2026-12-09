#!/usr/bin/env python3
"""실물 경기장 바닥 카펫 텍스처 (반복 가능, 시뮬레이션 real_look 용) 만들기.

12-09 실물 손목 카메라 사진 (shot6 오른쪽 아래 바닥) 에서 잰 값: 평균 sRGB (0.488, 0.480, 0.496), 화소 편차 0.029.
잔 얼룩 (1~3 mm) + 큰 얼룩 (2~3 cm, 약하게) + 드문 밝은 점. 한 장 = 0.5 m × 0.5 m (512 px, 약 1 mm/px).
가장자리가 이어지도록 주기 노이즈 (FFT) 로 만든다. 고정 seed 라 매번 같은 그림.

  python3 tools/panorama/make_carpet.py -o sim/assets/real_look/carpet.png
"""
import argparse

import numpy as np


def periodic_noise(n, scale_px, rng):
    """주기 경계 (이어 붙여도 이음매 없음) 가우시안 노이즈, 평균 0 편차 1."""
    f = np.fft.fftfreq(n)
    fx, fy = np.meshgrid(f, f)
    filt = np.exp(-(fx ** 2 + fy ** 2) * (np.pi * scale_px) ** 2 / 2)
    x = np.real(np.fft.ifft2(np.fft.fft2(rng.standard_normal((n, n))) * filt))
    return (x - x.mean()) / x.std()


def carpet(n=512, mean=(0.488, 0.480, 0.496), std=0.029, seed=1209):
    rng = np.random.default_rng(seed)
    fine = periodic_noise(n, 1.2, rng)                  # 잔 얼룩
    blotch = periodic_noise(n, 25, rng)                 # 큰 얼룩 (약하게)
    g = 0.85 * fine + 0.35 * blotch
    g = g / g.std() * std
    tint = periodic_noise(n, 3, rng)[..., None] * np.array([0.004, -0.002, 0.006])   # 살짝 보랏빛·회색 섞임
    img = np.asarray(mean)[None, None, :] + g[..., None] + tint
    flecks = rng.random((n, n)) < 0.004                 # 드문 밝은 점
    img[flecks] += 0.12
    return np.clip(img, 0, 1)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('-o', '--out', required=True)
    a = p.parse_args()
    import cv2
    img = carpet()
    cv2.imwrite(a.out, (img[..., ::-1] * 255).round().astype(np.uint8))
    print(f'{a.out}: 평균 {np.round(img.reshape(-1, 3).mean(0), 3)}, 편차 {np.round(img.reshape(-1, 3).std(0), 3)}')


if __name__ == '__main__':
    main()
