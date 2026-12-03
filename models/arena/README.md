## 공통 장비와 회차 준비
물품은 표시 구역 안의 무작위 위치에 받침 없이 바닥에 놓습니다. 세운 자세와 누운 자세를 모두 사용합니다. 회차 생성기가 세 물품을 서로 다른 표시 구역에 배정하고, 구역 안 위치·세움 또는 눕힘·수평 방향을 무작위로 뽑습니다. 물품 전체가 205 × 205 mm 테이프 구역의 안쪽 경계 안에 들어오고 바닥에 닿도록 높이를 계산합니다. 로봇의 미션 입력에는 센서 관측을 사용하세요. 회차 JSON은 환경 설정과 사후 검증용입니다. 손목 D435와 R6 장착부·전용 URDF를 사용합니다. 기본 Pi 카메라는 선택이며 그 밖의 로봇 하드웨어 변경은 허용하지 않습니다. print/에 A1용 6개를 배치한 3MF 파일이 있습니다.

# 프로젝트 3 · 바닥 수거와 손목 D435
6개 팀과 튜터가 도면을 하나씩 제출하고, 7개 중 하나를 추첨합니다. 선정 도면으로 독립된 미로를 최소 2개 설치합니다. 미로마다 출발점·바닥 수거 구역·수거함을 갖춥니다. 배포 장면은 후보 도면 예시입니다. 2개 운영 시 A는 1·2·3팀, B는 4·5·6팀이 교대합니다. 추가 기둥 12개와 체결물을 확보해 3개를 독립 설치할 경우 A는 1·2팀, B는 3·4팀, C는 5·6팀이 교대합니다. 각 미로에서 한 팀씩 동시에 실험합니다.

| 한 경기장 | 긴 벽판 720 mm | 짧은 벽판 380 mm | 3030 기둥 |
|---|---:|---:|---:|
| 한 곳 | 10 | 4 | 14 |
| 2개 합계 | 20 | 8 | 28 |
| 3개 독립 설치 | 30 | 12 | 42 |

2400 × 2000 mm 설치 구역 안에 외벽 네 면을 닫고 내부 칸막이 두 개를 설치합니다. 남·북쪽은 각각 긴 판 3장, 동·서쪽은 각각 긴 판 1장 + 짧은 판 1장 + 긴 판 1장입니다. 내부 칸막이는 짧은 판 한 장씩을 외벽 기둥에서 안쪽으로 연결합니다. 모서리와 분기점에서 기둥을 공유합니다. 두 미로의 설치 면적은 9.60 m²이고 운영 통로는 별도입니다. R5 체결물 수량과 분기점 3방향 조립 가능 여부를 실물로 확인하세요.

## 설치와 실행
지정 저장소 SpartaPA/waffle-mpx-lyrical에 robot-overlay 안의 파일을 같은 상대 경로로 적용합니다. 작업 중인 변경이 있다면 먼저 diff로 확인하세요. 아래는 압축을 푼 project3_isaac_assets 디렉터리에서 시작하는 예입니다.

```bash
ASSETS="$PWD"
cd ~/waffle_mpx
source src/tools/lyrical_env.bash
colcon build --symlink-install --packages-select turtlebot3_manipulation_description turtlebot3_manipulation_bringup turtlebot3_manipulation_moveit_config
source install/setup.bash
mkdir -p simulation/project3
python3 src/tools/export_urdf.py simulation/project3/waffle.urdf --project3-cameras
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" ~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_scene.py" simulation/project3/waffle.urdf --output simulation/project3 --world "$ASSETS/usd/rounds/round_007.usda"
```

### 새 회차 생성과 재현

압축을 푼 project3_isaac_assets 디렉터리에서 usd-core가 설치된 Python으로 실행합니다.

```bash
python3 tools/draw_round.py
```

배치만 확인할 때는 터미널에 출력된 번호의 usd/rounds/round_번호.usda를 Isaac Sim에서 엽니다. 로봇과 함께 실행할 때는 위 실행 예의 --world 인자에 같은 파일을 지정합니다. JSON과 USDA는 함께 생성됩니다. JSON에는 시드, 구역, 물품 이름, 자세(pose), 물품 밑면 중심의 월드 좌표(x_m, y_m, z_m), 회전각(yaw_deg, pitch_deg)이 들어 있습니다. 눕힌 물품의 밑면 중심은 원래 세웠을 때 바닥에 닿던 면의 중심입니다.

번호를 다시 지정하면 같은 배치를 재현합니다. 기본 자료로 세운 회차(4), 누운 회차(7), 두 자세가 섞인 회차(1)를 넣었습니다. 무작위 회차에 두 자세가 반드시 함께 나오는 것은 아닙니다.

```bash
python3 tools/draw_round.py --seed 4
python3 tools/draw_round.py --seed 7
```

장애물은 로봇을 실행하는 sim/project3_scene.py 명령에서 설정합니다. 위 실행 예의 --world 인자 뒤에 우회 시험은 --obstacle bypass, 접근로 차단 시험은 --obstacle blocking을 붙이세요. 전체 공정 평가는 장애물 옵션을 생략합니다.


## 카메라와 파지
- 차체 전방은 터틀봇 기본 Pi 카메라(선택), 손목은 D435(필수)입니다. 실물 robot.launch.py와 MoveIt move_group.launch.py 양쪽에서 project3_cameras:=true를 지정합니다. Pi 카메라를 장착하면 해당 보드의 카메라 드라이버를 별도로 실행해 아래 토픽과 프레임에 맞춥니다.
- Pi RGB는 /pi_camera/image_raw, 손목 RGB는 /camera/color/image_raw, 손목 정렬 깊이는 /camera/aligned_depth_to_color/image_raw입니다. ROS에서 각 토픽의 header.frame_id와 camera_info를 확인하고 팔을 움직여 영상과 TF의 관계를 확인하세요.
- 영상과 지시로 VLA가 미션 행동을 결정하고 그 출력으로 실물 로봇을 제어하면 단일 VLA, VLM과 VLA의 조합, 기존 제어기와의 조합을 모두 인정합니다. 손목 관측으로 파지 자세나 닫기 시점을 정하는 방식은 한 가지 예입니다. 같은 물품을 서로 다른 위치에 한 번은 세우고 한 번은 눕혀 두 회차의 영상·지시, 모델 원출력, 실제 명령, 집은 결과를 비교합니다. 완료는 수거함에 놓인 물품과 그리퍼 분리를 새 관측에서 확인해 판정합니다.
- robot/project3.urdf는 패키지 URI를 사용하는 확장본입니다. 조립 설명은 robot-overlay/design/project3/README.md, 출력용 파일은 해당 폴더의 D435_wrist_print_mm.stl입니다.

벽판 실물 규격은 긴 판 720 × 380 × 3 mm, 짧은 판 380 × 380 × 3 mm입니다. 3030 기둥은 30 × 30 × 380 mm입니다. 도면에서 기둥 중심 간격은 각각 750 mm와 410 mm로 잡았습니다. R5 체결 시 실제 간격을 확인하세요.
