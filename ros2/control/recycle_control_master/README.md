# recycle_control_master — control_master

주행·팔·VLA action 서버. 미션 쪽 `/cmd_vel` (+ control 이 보낸 Nav2 goal 의 collision_monitor 출력) · `/safety/heartbeat` 유일 발행자, 안전 R1~R11.
실행 파일 `control_master`, 컴포넌트 `recycle_mission::ControlMaster` (노드 이름 `control_master`).
보통은 `ros2 launch recycle_mission mission.launch.py` 로 세 Master 를 같이 띄운다. 파라미터는 `recycle_mission/config/mission.yaml` 의 `control_master:` 구역.

| 폴더 | 파일 | 역할 | 설계 Task |
|---|---|---|---|
| `src/node/` | `control_master.*`, `control_master_main.cpp` | 노드: 상태·E-stop·lease·heartbeat, 서버 넷을 가짐 (안전 R1~R11 목록은 `control_master.hpp`) | — |
| `src/drive/` | `drive_server.*`, `nav_client.*`, `carry_guard.*` | action `/control/drive`, Nav2 goal, 운반 중 낙하 감시 | DRIVE |
| `src/pick/` | `pick_server.*`, `vla_approach.*` | action `/control/pick`, VLA 접근 창 (`/vla/enable`) | PICK |
| `src/place/` | `place_server.*` | action `/control/place` | PLACE |
| `src/recover/` | `recover_server.*` | action `/control/recover` (SAFE_ARM 팔 HOME/CARRY → SELECT_RETRY 필요하면 물러나기) | RETRY |
| `src/shared/` | `base_motion.*`, `arm_client.*` | 바퀴 명령·`/arm_task` 클라이언트 — 여러 Task 가 같이 씀 | DRIVE · PICK · PLACE · RETRY |
| `src/safety/` | `goal_server.hpp`, `interlock.*` | goal 받기 전 E-stop·lease·팔–바퀴 인터록 검사 (`admit`), 모든 서버의 틀 | 전부 |

include 는 `src/` 기준 (`"drive/drive_server.hpp"`). 설치 헤더 `include/recycle_control_master/<폴더>/`,
다른 패키지에서 `recycle_control_master::control_master_component` (recycle_mission 통합 시험이 씀).
시험 (`test/`): `test_interlock`, `test_vla_approach_node`. 서버 단위·통합 시험 `test_control_master` 는 recycle_mission/test.
