---
name: pr15-wrist-d435-vendored
description: PR #15 (feat/wrist-d435-urdf, OPEN 2026-12-03) — 팀 손목 D435 URDF 적용 + 로봇 패키지 저장소 내재화(vcs 제거), 알려진 실패 2건
metadata:
  type: project
---

https://github.com/SpartaPA/PA_lv3_assignment_james/pull/15 , base develop, 2026-12-03 기준 OPEN (미머지). 머지되면 새로 반영될 것:
- URDF: 팀 수정판 waffle_urdf_fix.zip (12-02, 손목 D435) → `models/robot/turtlebot3_manipulation_wrist_d435.urdf` (기존 `_9fbf0c1.urdf` 삭제).
- 저장소 내재화 (waffle-mpx-lyrical b2d407c 기준): ros2/turtlebot3_manipulation_{description,hardware,bringup}, dynamixel_sdk, coin_d4_driver, topic_based_ros2_control, sim/isaac_bridge/ros_io.py, tools/export_urdf.py, learning/ (VLA 실행기 ros_policy.py·체크포인트). `waffle.repos`·`tools/ros_deps_source.repos` 삭제 → clone → rosdep → colcon build 만. 기존 ws 에 src/waffle-mpx-lyrical 남아 있으면 패키지 중복으로 colcon 거부 → 지우고 재빌드.
- 코드 변경: keepout 은 base_link 만 (camera_link 가 팔에 붙음, recompute.hpp 기본값 포함), 손가락 윤곽·안쪽 면 오프셋, 그리퍼 하한 -0.003, bringup `wrist_d435` 인자(기본 true), gripper_linkage_state → /joint_states_full (RSP 가 읽음), sim `--waffle-sim` → `--isaac-bridge`.
- 시험(작성자 보고): 15 패키지 빌드, mock bringup OK, recycle_* 279 tests 중 실패 2건(×2 집계): Collision.StationSideGraspPregraspClear, PlannerVsGate.StationSideGraspFullSequence — 새 손끝 길이로 pitch 0 에서 y=0.26 도달 불가 (도달 y 0.270~0.375). 받침대 측면 파지 pitch 15~20° 또는 파지 y≥0.33 결정 필요. 단, 발제는 바닥 집기라 받침대 시험 자체 재검토 여지.
- 미확인: 그리퍼 영점·방향(팀 수정 드라이버 기준), 최대 손가락 간격 약 59 mm (캔 53, 종이팩 55), Isaac 장면 손목 카메라로 재실행 안 함, MoveIt config 제외.
- joint2/3 한계(-0.57π~0.5π, -0.3π~0.44π)와 tick 변환(관절별 offset 없음)은 그대로 → 실물 out-of-bounds 문제와 무관하게 남음 ([[real-arm-opencr-diagnosis]]).

**How to apply:** #15 머지 전후로 내 작업 브랜치(feat/vlm-recompute 등)는 rebase 필요, 경로(models/robot, ros2/*) 바뀜. 같은 시기 #16(docs), #17(project3overview.md·tools/measure/measurements.yaml 측정값) 도 OPEN.
