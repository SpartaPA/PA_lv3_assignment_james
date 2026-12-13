---
name: recycling-robot-safety-findings
description: waffle-mpx-lyrical 기존 코드 안전 위험 (2026-11-30 실사) — 토크 OFF 낙하, 클램프 없음, E-stop 없음, 한계 확장 등
metadata:
  type: project
---

2026-11-30 팀 실사(읽기 전용) 결과, 이후 Safety Gate 설계 시 참고:
- on_error → on_deactivate → joints_torque(OFF): 시리얼 오류 1회로 팔 낙하 (turtlebot3_manipulation_system.cpp on_error/on_deactivate).
- opencr.cpp: rad→tick 클램프·NaN 검사 없음, cmd_vel ×100 int 절삭(0.01 단위).
- E-stop 코드 없음. JTC constraints 없음. teleop/레슨/VLA 가 /cmd_vel·joint_trajectory 토픽에 직접 발행 → collision_monitor 우회.
- 미커밋 robot.launch.py:28 이 hardware 모드 관절 한계 확장(j2 -2.15, j3 1.65, j4 -1.95), URDF limit 까지 바뀌어 MoveIt 도 접힘 영역 계획 가능. 한계값이 launch/arm_pose.py/learning/actions.py 3곳에 하드코딩.
- 기본 arm:=active → arm_pose.py 사전검사 우회.
- 카메라 D435 데크 수평 장착 → 시야 x ≥ 약 0.40 m, 팔 파지 영역은 차체 옆 → 겹침 0 (analysis/reach_fov.py, 2026-12-01 Isaac 에서 파지 자세 카메라에 벽만 보임으로 확인). 손목 카메라 추후 장착.

Safety Gate 제안: 컨트롤러 입력을 비공개 이름으로 remap 하고 Gate 만 publish, 최후 방어선으로 hardware write() 클램프(설계 변경, 사용자 승인 필요).

관련: [[recycling-robot-rules]], [[recycling-robot-goal]]
