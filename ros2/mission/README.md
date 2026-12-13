# mission/ — Mission Master (지시하는 쪽)

| 패키지 | 노드 | 내용 | launch |
|---|---|---|---|
| [`recycle_mission`](recycle_mission) | `mission_master`, `vlm_recompute` | Mission (IDLE·RUN·COMPLETE·ERROR) + Task (SEARCH·DRIVE·PICK·PLACE·FAIL·RETRY) 상태기계, 재시도 판단, 회차 기록. `config/mission.yaml` 에 세 Master 파라미터 | `ros2 launch recycle_mission mission.launch.py` (세 Master 를 같이 띄움) |

설계 대응: Task 마다 `src/tasks/<task>/` 폴더 = "무엇을 시킬지". 실제 실행은 `../perception/`·`../control/` 의 Master 가 Action 으로 받는다.
전체 지도는 [../README.md](../README.md).
