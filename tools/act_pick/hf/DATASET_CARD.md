---
tags: [lerobot, robotics, openmanipulator-x, turtlebot3]
---
# 재활용품 집기 손 시연 (와플봇 + OpenMANIPULATOR-X, 2026-12-03~04)

토크를 끈 팔을 손으로 움직인 시연(kinesthetic). 손목 RealSense D435, 서 있는 물체 1개, 로봇 정면 근처.
수집·변환 코드: 팀 저장소 `tools/act_pick` (`pi_rec.py`, `data_tools/`).

| 저장소 | 내용 |
|---|---|
| `recycle-v2-train` | LeRobot v3.0 학습 데이터셋: 34 에피소드, 4574 프레임, 10 fps. 그리퍼 상태 0, action = 0.1 s 뒤 관절값(joint1~4) |
| `recycle-real-eps` | 변환 전 에피소드 42개(`epNNN_<물체>_upright/`: data.npz, meta.json, rgb/). 캔 ep001~012(찌그러진 캔 010~012), 페트 ep101~112, 종이팩 ep201~218. `v1_train.txt`(34) / `v1_eval.txt`(ep009, ep112, ep214) |
| `recycle-real-bags` | 원본 rosbag2(mcap): /joint_states, /camera/color/image_raw/compressed, camera_info, /safety/*. 시험용 bag 포함 |

## 주의
- 관절값은 **이 로봇의 영점 기준**(ㄱ자 자세에서 j1 +0.822, j2 −0.788, j3 −0.764, j4 −0.072 rad). 다른 로봇·영점 통일 후 데이터와 섞으려면 관절별로 이 값만큼 변환.
- 그리퍼 값은 부팅마다 기준점이 바뀌어 학습에서 제외.
- 영상 배경에 실습실 사람·물건이 찍혀 있음 → **비공개 유지**.
