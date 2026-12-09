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

## 물체 지도 (ObjectMap, 2026-12-07)

관측 중인 프레임(전체 스캔·근처 다시 보기 OBSERVE, 집기 전 재관측 TARGET)을 `object_map.frame`(기본 map)에 넣어 회차 내내 기억합니다.

- 짝짓기: 프레임마다 가까운 순서로 짝을 짓고, 한 항목에는 한 프레임에 관측 하나만 붙입니다. 그래서 가까운 두 물체가 하나로 합쳐지지 않습니다.
- 무게: 카메라에서 0.6 m 안의 관측은 1, 그보다 멀면 (0.6/거리)², 2.5 m보다 멀면 버립니다.
- 확정: 관측 3 프레임 이상이고 퍼짐이 4 cm 이하여야 확정됩니다. 확정 항목만 규칙 선택(SELECT), known_items, Nav2 장애물(`scan_items`)에 쓰입니다.
- 지움: SPOT_EMPTY가 성공하면(집어 감) 지웁니다. TARGET 재관측 때 프레임은 충분히 왔는데 한 번도 안 보였을 때도 지웁니다. 확정 못 한 항목은 20 s 동안 다시 안 보이면 버립니다.
- SEED: 전체 스캔 물품으로 지도를 새로 채우며, 이때 들어온 항목은 바로 확정입니다.
- 발행:
  - `/perception/object_map`: DetectedObjectArray, 확정 항목만, transient_local
  - `/perception/object_map/markers`: RViz용. 흐린 것은 후보, 진한 것은 확정입니다.
- 부저(`/recycle/buzzer`): 새로 확정되면 울립니다. 물체 확정과 수거함 등록은 1 (올라감) ×1, 미션 성공은 1×3, 실패는 3 (오류음)×2 입니다. 액션 결과 부저(`action_buzzer`)는 기본 끔입니다.

| 파라미터 | 기본 | 뜻 |
| --- | --- | --- |
| `object_map.enabled` | true | 끄면 예전처럼 관측 묶음만 씀 |
| `object_map.use_for_select` | true | 규칙 선택 후보를 지도 확정 항목으로. 지도 TF가 없으면 관측 묶음 |
| `object_map.clear_on_scan` | false | 전체 스캔 reset마다 지도 비우기 (예전 방식) |
| `object_map.camera_frame` | camera_color_optical_frame | 거리 무게. 없으면 base_frame |
| `object_map.confirm_observations` / `confirm_std_m` | 3 / 0.04 | 확정 조건 |
| `object_map.gate_m` / `remove_radius_m` | 0.12 / 0.10 | 짝짓기 / 지우기 반경 |
| `object_map.beep` | true | 확정 부저 |

VLM 대상 선택은 영상 상자와 맞추기 위해 지금처럼 이번 관측 묶음을 씁니다.
