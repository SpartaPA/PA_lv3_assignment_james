# turtlebot3_manipulation_description — 수정 로봇 모델 (URDF)


- Onshape로 다시 만든 실물 팔 메시를 쓴다. 손목 회전(J5) 모터 없음, 그리퍼는 크랭크·로드 링크 포함, 라이다는 LDS-03 메시.
- 함께 쓰는 패키지는 이 저장소 `ros2/` 에 같이 들어 있다: `turtlebot3_manipulation_bringup`, `turtlebot3_manipulation_hardware`
  (`ros2_control` xacro 가 이 플러그인을 부른다), `topic_based_ros2_control` (Isaac 시뮬 모드). 실제 기동은 `recycle_bringup/robot.launch.py`.
- MoveIt 설정(`turtlebot3_manipulation_moveit_config`)은 이 저장소에 없다 (쓰려면 아래 move_group 수정 참고).

## 손목 D435 (12-02)

D435 는 차체 앞이 아니라 손목(link5 위 브라켓)에 달려 있다. `urdf/turtlebot3_manipulation.urdf.xacro` 의 인자
`wrist_d435` (기본 `true`, `false` 면 예전 차체 앞 카메라) 로 고른다. 근거는 xacro 주석에 있다.

- 브라켓 위치: 설계 좌표(OMX 원래 link5 기준)를 우리 Onshape link5 의 나사 축·앉는 면에 맞춰 (-0.95, -0.05, -0.38) mm 옮김.
- 카메라 각도: 실물 팔 자세 10 개에서 깊이 영상의 바닥 평면으로 잼 → pitch 27.8 도, roll 1.6 도 (설계 30 도).
  Isaac 시뮬에서도 카메라와 TF 가 0.1 도 / 0.2 cm 안으로 맞음.
- 손목 모드에서 joint4 하한 -1.30 rad: 브라켓-link4 간격이 -1.30 에서 10.4 mm, -1.60 에서 닿음 (우리 모델 계산, MoveIt 시뮬에서도 같음).
  URDF 와 ros2_control 둘 다.
- `launch/model.launch.py` 는 `wrist_d435:=...` 를 넘긴다.
- (팀 zip 기준 메모) **bringup·MoveIt 쪽 두 파일도 고쳐야 한다** — `turtlebot3_manipulation_bringup` 은 이 저장소에 고친 것이 들어 있음. 안 고치면 로봇 모델은 손목형인데 MoveIt SRDF 는 차체형이라
  시작 자세부터 `link5-wrist_bracket` 자기충돌로 막힌다.
  - `turtlebot3_manipulation_bringup/launch/robot.launch.py`: `DeclareLaunchArgument('wrist_d435', default_value='true')`
    추가, xacro mappings 에 `'wrist_d435': str(arg('wrist_d435').lower() in ('true', '1')).lower()`.
  - `turtlebot3_manipulation_moveit_config/launch/move_group.launch.py`: 같은 인자를 선언하고,
    `config.pop('robot_description', None)` 바로 뒤에:

```python
    if LaunchConfiguration('wrist_d435').perform(context).lower() in ('true', '1'):
        semantic = ET.fromstring(config['robot_description_semantic'])     # import xml.etree.ElementTree as ET
        for pair in list(semantic.findall('disable_collisions')):
            if {pair.get('link1'), pair.get('link2')} & {'d435_mount', 'camera_link'}:
                semantic.remove(pair)       # 카메라가 팔과 같이 움직이니 차체·link1~3 과의 검사를 다시 켬
        for a, b in [('link5', 'wrist_bracket'), ('wrist_bracket', 'camera_link'), ('link5', 'camera_link')]:
            ET.SubElement(semantic, 'disable_collisions', link1=a, link2=b, reason='Adjacent')
        config['robot_description_semantic'] = ET.tostring(semantic, encoding='unicode')
```

## 그리퍼 끝 값 (실측 아님)

`urdf/open_manipulator_x.urdf.xacro`, link5(joint4 회전축) 기준 x 방향:

| 항목 | 이 URDF | 튜터님 RM-X52 (`SpartaPA/waffle_rmx52_261127`) |
|---|---|---|
| `end_effector_joint` | 135.3 mm | 126.0 mm |
| 손가락 메시 맨 끝 | 145.3 mm | 146.6 mm |
| 손가락 안쪽 패드 중심 | 약 124.8 mm | 약 126.3 mm |
| 손가락 joint origin (x, ±y) | 70.6, ±28.3 mm | 81.7, ±21 mm |
| 손가락 한계 | −3 .. 20 mm | −10 .. 19 mm |

- 위 값은 모두 CAD/메시에서 계산한 값이고 **실물을 자로 잰 값이 아니다.**
- 이 URDF의 `end_effector`(135.3)는 "손가락 끝에서 10 mm 안쪽"으로 만든 값이다. RM-X52의 126은 패드 중심이다.
- 실물에서 joint4 회전축 중심 → 닫힌 손가락 맨 끝을 재서 145 mm 근처인지 확인한 뒤 쓰는 게 안전하다.

## 출처 / 라이선스

ROBOTIS `turtlebot3_manipulation`(Apache 2.0)을 튜터님 레포가 고친 것을 다시 실물 팔에 맞게 고친 것이다.
