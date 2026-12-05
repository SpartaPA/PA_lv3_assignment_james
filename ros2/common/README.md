# common/ — 여러 Master 가 같이 쓰는 것 (노드 없음)

| 패키지 | 종류 | 내용 | 쓰는 곳 |
|---|---|---|---|
| [`recycle_interfaces`](recycle_interfaces) | msg·srv·action | Master 간 Action 6개, MissionStatus, 물체·안전·팔 작업 인터페이스 | 모든 패키지 |
| [`recycle_kinematics`](recycle_kinematics) | C++ 라이브러리 | URDF 순기구학·OpenManipulator-X IK·충돌 상자 | safety_gate·manipulation·vla·mission |
| [`recycle_mission_core`](recycle_mission_core) | C++ 라이브러리 | 상태기계 순수 로직·파라미터·VLM 대상 선택 규칙·회차 기록 | 세 Master (mission·perception·control) |

설계 대응: 3 Master 사이의 약속 (인터페이스) 과 공용 규칙. 전체 지도는 [../README.md](../README.md).
