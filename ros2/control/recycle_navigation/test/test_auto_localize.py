import math

import numpy as np
from recycle_navigation.auto_localize import (choose_prior, distance_field, global_search,
                                              launch_pose, load_pose, MapScorer, pick, save_pose,
                                              scan_points)

RES = 0.02


def room(w=2.2, h=1.8, box=True):
    """벽으로 둘러싼 방 (지도 원점 (0, 0)). box=True면 한쪽 구석에 상자를 둬 대칭을 깬다."""
    W, H = int(w / RES), int(h / RES)
    g = np.zeros((H, W), dtype=np.int16)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 100
    if box:
        g[5:20, W - 30:W - 15] = 100
    return g


def raycast(grid, x, y, yaw, n=360, max_range=6.0):
    """지도에서 (x, y, yaw) 로봇이 보는 가상 스캔 (거리 목록, 0°부터 반시계 n개)."""
    ranges = []
    for k in range(n):
        a = yaw + 2 * math.pi * k / n
        r = 0.05
        while r < max_range:
            i, j = int((x + r * math.cos(a)) / RES), int((y + r * math.sin(a)) / RES)
            if not (0 <= i < grid.shape[1] and 0 <= j < grid.shape[0]) or grid[j, i] >= 50:
                break
            r += RES / 2
        ranges.append(r if r < max_range else math.inf)
    return ranges


def search(grid, pose):
    dist = distance_field(grid, RES)
    scorer = MapScorer(dist, 0.0, 0.0, RES)
    pts = scan_points(raycast(grid, *pose), 0.0, 2 * math.pi / 360, 0.1, 6.0)
    jj, ii = np.nonzero((grid == 0) & (dist >= 0.10))
    sel = ((jj % 2) == 0) & ((ii % 2) == 0)
    free = np.stack([(ii[sel] + 0.5) * RES, (jj[sel] + 0.5) * RES], axis=1)
    return global_search(scorer, free, pts)


def close_to(c, pose, xy=0.04, yaw_deg=3.0):
    return (math.hypot(c[2] - pose[0], c[3] - pose[1]) < xy
            and abs(math.degrees(math.atan2(math.sin(c[4] - pose[2]),
                                            math.cos(c[4] - pose[2])))) < yaw_deg)


def test_finds_pose_anywhere_in_an_asymmetric_room():
    grid = room(box=True)
    for pose in ((0.6, 0.5, math.radians(30)), (1.5, 1.2, math.radians(-120))):
        cands = search(grid, pose)
        best, n_close = pick(cands, prior=None)
        assert close_to(best, pose), (best, pose)
        assert best[1] > 0.9          # 맞는 점 비율
        assert n_close == 1           # 상자 덕분에 대칭 후보 없음


def test_symmetric_room_gives_two_candidates_and_prior_decides():
    grid = room(box=False)
    pose = (0.6, 0.5, math.radians(20))
    mirror = (2.2 - 0.6, 1.8 - 0.5, math.radians(200))   # 방 중심으로 180° 돌린 자리
    cands = search(grid, pose)
    _, n_close = pick(cands, prior=None)
    assert n_close >= 2
    near_true, _ = pick(cands, prior=(0.7, 0.4, 0.0))
    near_mirror, _ = pick(cands, prior=(1.5, 1.3, math.pi))
    assert close_to(near_true, pose)
    assert close_to(near_mirror, mirror)


def test_last_pose_round_trip(tmp_path):
    f = tmp_path / 'sub/last_pose.yaml'
    assert load_pose(f) is None
    save_pose(f, 1.23456, -0.5, 3.0)
    assert load_pose(f) == (1.2346, -0.5, 3.0)
    f.write_text('not: [valid')
    assert load_pose(f) is None


def test_launch_pose_empty_means_not_given():
    assert launch_pose('', '', '') == ((0.0, 0.0, 0.0), False)
    assert launch_pose('-1.85', '-0.40', '1.64') == ((-1.85, -0.4, 1.64), True)
    assert launch_pose('0', ' ', '') == ((0.0, 0.0, 0.0), True)     # 0 이라도 직접 주면 준 것


def test_given_launch_pose_beats_stale_last_pose():
    """Nav2 를 끈 동안 로봇을 출발 자리로 옮겼으면 저장된 위치는 낡았다 → 직접 준 x/y/yaw 로 가른다."""
    grid = room(box=False)
    pose = (0.6, 0.5, math.radians(20))
    mirror = (2.2 - 0.6, 1.8 - 0.5, math.radians(200))
    cands = search(grid, pose)
    stale_last = (1.4, 1.2, math.pi)                     # 지난번에 멈춘 자리 (반대편 근처)
    given = (0.6, 0.5, 0.3)
    prior, src = choose_prior(given, stale_last, prefer_arg=True)
    assert src == 'launch x/y/yaw'
    assert close_to(pick(cands, prior)[0], pose)
    prior, src = choose_prior(given, stale_last, prefer_arg=False)   # 안 줬으면 예전대로 저장된 위치
    assert src == '저장된 마지막 위치'
    assert close_to(pick(cands, prior)[0], mirror)
    assert choose_prior(given, None, prefer_arg=False) == (given, 'launch x/y/yaw')
