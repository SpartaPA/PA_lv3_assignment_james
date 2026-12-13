# platform/ — 실행 진입점·로봇 모델·하드웨어 (Master 밖)

| 패키지 | 노드 | 내용 | launch |
|---|---|---|---|
| [`recycle_bringup`](recycle_bringup) | `teleop`, `image_throttle.py` | 실행 진입점 (`robot.launch.py`·`navigation.launch.py`·`record.launch.py`), 속도·컨트롤러·지도 설정. 한 줄 실행: `pi_all.launch.py` (Pi: robot·perception·navigation·mission·record 를 그대로 include) · `laptop_all.launch.py` (노트북: VLM + VLA 실행기 + 어댑터) — 사용법 [docs/team_guide.md](../../docs/team_guide.md) 3절 | — |
| [`recycle_description`](recycle_description) | `gripper_linkage_state` | URDF·메시 (TF 의 근원). 펼친 한 벌은 `models/robot/recycle_bot.urdf` (`tools/expand_urdf.sh`) | `robot.launch.py` |
| [`recycle_hardware`](recycle_hardware) | — (ros2_control 플러그인) | OpenCR·다이나믹셀 하드웨어 인터페이스 | `robot.launch.py` |

| 하위 폴더 | 내용 |
|---|---|
| [`third_party/`](third_party) | `coin_d4_driver` (LiDAR), `dynamixel_sdk`, `topic_based_ros2_control` (Isaac 연결) — upstream 그대로 |
| [`firmware/opencr_fw`](firmware/opencr_fw) | OpenCR 펌웨어 바이너리·소스·업로드 도구. ROS 패키지 아님 (`COLCON_IGNORE`). 사용은 `tools/dxl/opencr_dump.sh` |

전체 지도는 [../README.md](../README.md).
