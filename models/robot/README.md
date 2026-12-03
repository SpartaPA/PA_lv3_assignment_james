# 로봇 모델 (TurtleBot3 Waffle + OpenManipulator-X, 손목 D435)

`turtlebot3_manipulation_wrist_d435.urdf` — `ros2/turtlebot3_manipulation_description` (**팀 수정 URDF `waffle_urdf_fix.zip`, 2026-12-02**) 의 xacro 를 펼친 한 파일
(`use_fake_hardware:=true`, `wrist_d435` 기본 true, 카메라 광학 프레임 포함).

- 쓰는 곳: 단위 테스트(kinematics · safety_gate · manipulation · mission · vla)와 `tools/analysis/`·`tools/measure/` 의 IK·시야·실측 비교.
- 메시는 들어 있지 않고 `package://turtlebot3_manipulation_description/...` 를 가리킨다 → `ros2/turtlebot3_manipulation_description/meshes/`.

## 팀 수정 URDF 에서 바뀐 것 (이전 9fbf0c1 대비)

| 항목 | 이전 (9fbf0c1) | 지금 |
|---|---|---|
| D435 | 차체 앞 (`base_link` 고정) | 손목 브라켓 (`link5 → wrist_bracket → camera_*`), pitch 27.8° roll 1.6° |
| joint4 하한 | -1.79 rad | -1.30 rad (브라켓-link4 충돌) |
| 그리퍼 `gripper_left_joint` | -0.010 ~ 0.019 m | -0.003 ~ 0.020 m |
| `end_effector_link` (link5 기준) | x 126.0 mm | x 135.3 mm, z -1.6 mm (CAD, 실측 아님) |
| 팔 메시 | OMX 기본 | Onshape 실물 (충돌형상도 메시) |
| 그리퍼 링크 | 손가락만 | 크랭크·로드 관절 추가 (`gripper_linkage_state.py` → `/joint_states_full`) |
| 팔 모터 프로파일 (ros2_control) | 가속 100 / 속도 500 | 가속 7 / 속도 80 |

- keepout 은 이제 `base_link` 만 (`camera_link` 는 팔에 달려 고정 상자가 아님).
- ⚠ zip README: 그리퍼 값은 팀 수정 하드웨어 드라이버 기준. 튜터님 드라이버로 실물 그리퍼를 움직이기 전에 영점·방향을 확인할 것.

## 다시 만들기

```bash
tools/expand_urdf.sh      # ros2/turtlebot3_manipulation_description xacro → models/robot/turtlebot3_manipulation_wrist_d435.urdf
```

관절 한계가 바뀌면 테스트가 알려 준다.
