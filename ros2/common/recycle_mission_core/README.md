# recycle_mission_core — 세 Master 공통 라이브러리 (ROS 노드 없음)

`mission_master` (recycle_mission) · `perception_master` (recycle_perception_master) · `control_master` (recycle_control_master)
가 같이 링크하는 공유 라이브러리 `recycle_mission_core`. 네임스페이스는 `recycle_mission::`.
다른 패키지에서: `find_package(recycle_mission_core)` → `recycle_mission_core::recycle_mission_core`,
`#include "recycle_mission_core/<폴더>/<이름>.hpp"`.

| 폴더 (`src/` · `include/recycle_mission_core/`) | 파일 | 역할 | 쓰는 Task |
|---|---|---|---|
| `logic/` | `mission_logic` | Mission·Task·Action 이름, 전이 (`next_task`), 재시도 규칙 (`retry_policy`), 기하 — 순수 함수 | 전부 |
| `logic/` | `grasp_check` | 파지 cell IK·KeepOut 검사 | PICK |
| `logic/` | `vla_approach_logic` | VLA 접근 pre-grasp 목표·결과 처리 | PICK |
| `params/` | `mission_params`, `class_params` | 파라미터 선언·검사, 종류별 값 | 전부 |
| `select/` | `target_select`, `target_select_step` | VLM 대상 선택 규칙 (반사 필터·보류) + SelectTarget 서비스 단계 | SEARCH |
| `record/` | `run_record`, `cycle_log` | 회차 (run) 기록, 사이클 JSON 줄 | 전부 |

시험 (`test/`): `test_mission_logic` (control_master 소스의 feedback 단계 이름도 `../../control/recycle_control_master/src` 를 하위 폴더까지 읽어 대조),
`test_run_record`, `test_target_select`, `test_target_select_step`, `test_vla_approach`.
