# recycle_perception_master — perception_master

관측 병합·VLM 대상 선택·확인 action 서버. 바퀴·팔 명령 없음.
실행 파일 `perception_master`, 컴포넌트 `recycle_mission::PerceptionMaster` (노드 이름 `perception_master`).
보통은 `ros2 launch recycle_mission mission.launch.py` 로 세 Master 를 같이 띄운다. 파라미터는 `recycle_mission/config/mission.yaml` 의 `perception_master:` 구역.

| 폴더 | 파일 | 역할 | 설계 Task |
|---|---|---|---|
| `src/node/` | `perception_master.*`, `perception_master_main.cpp` | 노드: 구독 (`/recycle/objects` · `/recycle/bin_objects` · `/mission/status` · TF), `/perception/status`, 서버 둘을 가짐 | — |
| `src/search/` | `search_server.*` | action `/perception/search_object` (OBSERVE / SELECT, VLM 대상 선택) | SEARCH |
| `src/observe/` | `observe_check_server.*` | action `/perception/observe_check` (TARGET 집기 전 재확인 · SPOT_EMPTY · IN_BIN 수거 확인) | PICK · PLACE |

include 는 `src/` 기준 (`"search/search_server.hpp"`). 설치 헤더 `include/recycle_perception_master/<폴더>/`,
다른 패키지에서 `recycle_perception_master::perception_master_component` (recycle_mission 통합 시험이 씀).
