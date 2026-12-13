---
name: env-sub-current-user
description: "[서브 환경] 지금 이 노트북을 쓰는 사용자의 환경 (12-12 확인) — 메인 환경(recycling-robot-env)과 다르면 이쪽 우선, 메인은 덮지 않음"
metadata:
  node_type: memory
  type: project
  originSessionId: 462fdf27-83ad-428a-8d0e-a3bc4771c5b2
  modified: 2026-12-12T06:37:40.096Z
---

**서브 = 현재 사용자 환경** (2026-12-12 사용자 확인 + 실제 조회). 메인 [[recycling-robot-env]] 은 계정 원래 환경으로 그대로 둔다.
이 사용자와 작업하는 동안은 서브 값을 쓰고, 메인과 다른 점은 여기에만 적는다.

- 로봇: `pa3rpi` (ssh `pa3@`, ROS_DOMAIN_ID 11) — 사용자 확인
- Pi IP: DHCP 로 바뀜 (12-12 = 10.2.170.57, 예전 .109) → `getent hosts pa3rpi.local` 로 조회. 새 IP 는 ssh known_hosts 등록 필요(사용자가 직접)
- 노트북 ROS: `/opt/ros/lyrical` 없음, `~/ros2_lyrical/install/setup.bash`(소스 빌드) + `~/lv3_host_ws`
- 팔 영점 `PICK_JOINT_ZERO=-2.356,-0.788,-0.764,-0.072`, 영점 = 사용자 자기 로봇 실측 (robots/pa3.env). 수집기 그리퍼는 12-12 GRIPPER_CLOSED -0.011·OPEN_SIGN +1·OPEN_SPAN 0.030 (서버 gripper_dir -1 = 닫는 방향이라 SIGN 은 +1, -0.0139 는 조이기 목표가 한계 밖) — check 통과 — 다시 재자고 하지 말 것 [[feedback-no-remeasure]]
- 있음: ~/act_models/real_v6_050000, ~/act_pick_env/act/.venv(lerobot-train), ~/act_pick_data/lerobot/recycle_v6_ik_1208, ~/lv3.sh. 없음: ~/act_pick_data/real_auto (첫 수집 전)
- 디스크 95% (남은 21 GB)
- ACT 수집 장소의 회색 카펫 바닥 = 실제 경기장 바닥과 같음 (사용자 12-12). 바뀔 수 있는 건 조명뿐 → 어그멘테이션은 조명(밝기·대비·색) 중심

새로 바뀐 환경 값이 생기면 메인이 아니라 이 파일을 갱신한다. [[feedback-env-may-differ]]
