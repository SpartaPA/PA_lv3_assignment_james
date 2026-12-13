---
name: real-arm-opencr-diagnosis
description: 2026-12-02 실물 OpenCR·팔 실측 — 통신·ID 정상, arm_controller 가 joint2/joint3 URDF 범위 밖 값으로 unconfigured, 원인 미확정
metadata:
  type: project
---

출처: 사용자 문서 ~/Downloads/opencr_ros2_diagnosis_summary_2026-12-02.md (Pi 4, Ubuntu 26.04.1, Lyrical, Pi 쪽 저장소 ~/git/PA_lv3_assignment_james).

확인된 것 (실측):
- 펌웨어 `turtlebot3_manipulation_fast.opencr` V261126F3 (노트북 opencr_ld_shell_x86, /dev/ttyACM0, CRC 일치). 저장소 ros2/opencr_fw/share_V261126F3/ 에 같은 이름 파일 있음 (PR #13).
- OpenCR Model 20480, Connected manipulator/wheels, HW init·activate·torque ON 성공.
- usb_to_dxl 로 ID 스캔 (Proto 2.0, 1 Mbps): 바퀴 1·2 (model 1030), 팔 11~15 (model 1020) 전부 응답 → ID 누락 없음.
- 컨트롤러: jsb·diff_drive·gripper·imu active, **arm_controller unconfigured** (update 중 "Joint position is out of bounds" joint2).
- /joint_states: j1 -0.073631, **j2 -2.066272** (하한 -1.790708 = -0.57π, 0.276 rad 밖), **j3 1.517107** (상한 1.382301 = 0.44π, 0.135 rad 밖), j4 0.719437. 역산 tick 추정 ≈ 2000/701/3037/2517 (직접 읽은 raw tick 아님).
- 드라이버 read() 는 tick→rad 변환(0..4096 ↔ -π..π, 중앙 2048)만, 관절별 offset/부호 없음. src xacro = install xacro (cmp 동일).
- 사용자가 보낸 액션 주소 `/safety/arm/follow_joint_trajectory` 는 이 기동에 없었음 (실제: /arm_controller/follow_joint_trajectory, /gripper_controller/...). 즉 Safety Gate 가 그 기동에 안 떠 있었거나 이름이 다름 — 확인 필요.

**사용자가 영점 조절을 이미 했다고 함 → 재영점이 원인이라고 단정 금지.** 원인 후보: 영점 보정값이 V261126F3 에 반영 안 됨 / 펌웨어 tick 기준·방향과 드라이버 가정 불일치 / 관절 부호·좌표계 / 실물 가동범위 vs URDF.

**Why:** 팔이 안 움직이는 직접 원인. 추측으로 한계를 넓히면 안전 위험 ([[recycling-robot-safety-findings]], [[recycling-robot-rules]]).
**How to apply:** URDF 한계 확장·손으로 관절 돌리기·unconfigured 상태로 궤적 반복·펌웨어 반복 업로드 금지. 순서: 영점 저장 위치 확인 → 펌웨어 소스의 offset/present_position 처리 → 기준 자세에서 raw tick vs ROS rad 비교 → 원인 특정 후 최소 수정 → arm_controller active 유지 확인 → 그 뒤 저속·소각도 시험. PR #15 는 같은 한계·같은 변환식이라 이 문제를 해결하지 않음 ([[pr15-wrist-d435-vendored]]).

2026-12-03 코드 확인 (Claude): 펌웨어 V261126F3 (ros2/opencr_fw/turtlebot3_manipulation_fast, 공식 V221004R1 + patch) 는 팔 Present Position(XL430 주소 132)을 syncRead 해서 그대로 복사. 펌웨어·ROS 드라이버 어디에도 Homing Offset(20)·Drive Mode(10) 쓰기·관절별 offset 없음 → 모터 EEPROM 에 Homing Offset 으로 한 영점은 유지·반영됨, 그 외 방식(다른 SW 설정 파일 등)은 이 경로에 안 들어옴. 다음 확인: 영점 조절 방식, 기동 때 팔의 실제 자세(범위 밖에 놓인 채 켰는지), 기준 자세에서 /joint_states 비교. 12/03 PR #15·#16·#17 머지됨.

2026-12-03 원인 특정: 사용자 사진 = 팔 휴식 자세(위팔이 뒤로 수평 아래까지 젖혀져 팔꿈치가 판에 기댐) → j2 -118°·j3 87° 와 일치. 영점 문제 아님, **켤 때 실제 자세가 URDF 범위 밖**. 토크 OFF(종료) 때마다 이 자세로 떨어짐. ros2_control 6.9 (Lyrical) resource manager 의 joint_limits 리미터(compute_position_limits)가 실제 위치가 범위 밖이면 예외 → arm_controller 비활성 → arm_controller 로는 범위 안으로 되돌리는 명령 자체가 불가. 해결 후보: 하드웨어 플러그인 on_activate 에서 저속 자동 복귀(Gate 밖이라 조건 엄격히) / 켜기 전 수동 자세 / URDF 확장(휴식 자세가 판 접촉이라 비권장). 사용자 결정 대기.

2026-12-03 구현: 사용자 승인 방식 = 구동 전 휴식 자세 그대로, 하드웨어 on_activate 에서 범위 밖 관절만 한계+0.10 rad 까지 저속 복귀 (startup_recover.hpp, 파라미터 startup_recover_* 는 ros2_control xacro). 브랜치 feat/hw-startup-recover (워크트리 scratchpad/wt-hw-recover), 컨테이너 격리 빌드(build_recover/install_recover, src/waffle-mpx-lyrical 은 안 지움) 시험 9/9 통과. **commit 은 권한 검사에 막힘 → 사용자가 직접 commit/push/PR** (scratchpad msg-hw-recover.txt, pr-hw-recover.md). 실물 미시험.
