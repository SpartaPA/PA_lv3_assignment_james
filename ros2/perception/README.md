# perception/ — Perception Master (보는 쪽, 바퀴·팔 명령 없음)

| 패키지 | 노드 | 내용 | launch |
|---|---|---|---|
| [`recycle_perception_master`](recycle_perception_master) | `perception_master` | SEARCH (관측 병합·VLM 대상 선택), PICK 전 재확인·PLACE 수거 확인 action 서버 | `mission.launch.py` |
| [`recycle_perception`](recycle_perception) | `region_item_detector`, `object_localizer` | 깊이 + 지도 영역 위 물품 탐지 / 2D 탐지 + 깊이 위치 | `perception.launch.py` |
| [`recycle_perception_py`](recycle_perception_py) | `vlm_verifier`, `sim_color_detector` | VLM (`/recycle/vlm_select`·`/recycle/vlm_check`) / Isaac 색 탐지 | `perception.launch.py vlm:=true` |

설계 대응: SEARCH 실행 + PICK·PLACE 의 확인 단계. 전체 지도는 [../README.md](../README.md).
