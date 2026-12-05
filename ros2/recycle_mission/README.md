# recycle_mission — mission_master (+ 세 Master 실행·설정·통합 시험)

미션 3 Master 는 패키지 4개로 나뉜다. 폴더 이름 = 설계 Task.

| 패키지 | 노드 (실행 파일 / 컴포넌트) | 하는 일 |
|---|---|---|
| `recycle_mission` (여기) | `mission_master` / `recycle_mission::MissionMaster` | Mission (IDLE·RUN·COMPLETE·ERROR) + Task 상태기계, 재시도, 회차 기록. `launch/mission.launch.py` 가 세 Master 를 같이 띄움 |
| `recycle_perception_master` | `perception_master` / `recycle_mission::PerceptionMaster` | 관측 병합·VLM 대상 선택·확인 action 서버 |
| `recycle_control_master` | `control_master` / `recycle_mission::ControlMaster` | 주행·팔·VLA action 서버, `/cmd_vel` 유일 발행자, 안전 R1~R11 |
| `recycle_mission_core` | (노드 없음, 라이브러리) | 세 Master 공통 로직·파라미터·대상 선택·기록 |

## 설계 Task → 폴더

| Task | mission (지시) | 하위 Master (실행) |
|---|---|---|
| SEARCH | `src/tasks/search` | `recycle_perception_master/src/search` |
| DRIVE | `src/tasks/drive` | `recycle_control_master/src/drive` |
| PICK | `src/tasks/pick` | `recycle_control_master/src/pick` + `recycle_perception_master/src/observe` (집기 전 재확인) |
| PLACE | `src/tasks/place` | `recycle_control_master/src/place` + `recycle_perception_master/src/observe` (수거 확인) |
| FAIL | `src/tasks/fail` | (mission 안에서 처리) |
| RETRY | `src/tasks/retry` | `recycle_control_master/src/recover` |

## 이 패키지 폴더

| 폴더 | 내용 |
|---|---|
| `src/node/` | `mission_master` 노드 (`mission_master.*`, `mission_master_main.cpp`), 공통 상태 `mission_context.hpp`, 사이클·단계 기록 `stage_recorder.*`, 하위 Master action 클라이언트 `master_client.hpp` |
| `src/tasks/` | `task_base.hpp` (Task 공통 틀) + Task 마다 폴더 `search/ drive/ pick/ place/ fail/ retry/` (`*_task.{hpp,cpp}`) |
| `src/tools/` | `vlm_recompute` (VLM 선택 기록 재계산, `tools/metrics/recompute_vlm.py` 가 `lib/recycle_mission/vlm_recompute` 로 찾음) |
| `config/mission.yaml` | 세 Master 파라미터 (노드 이름 구역 `mission_master:` · `perception_master:` · `control_master:`) |
| `launch/mission.launch.py` | 세 Master 실행 (`masters:=container` 기본 / `process`) |
| `test/` | 세 Master 를 같이 쓰는 통합 시험 (`test_mission_hold`, `test_control_master`, `test_perception_master`), `test_master_client`, `test_mission_config` |

## 명령

```bash
colcon build --packages-up-to recycle_mission        # 네 패키지 모두 빌드 (recycle_mission 이 나머지 셋에 의존)
ros2 launch recycle_mission mission.launch.py         # 세 Master (container)
ros2 run recycle_mission mission_master               # 노드 하나씩 (process): 아래 둘도 같이
ros2 run recycle_perception_master perception_master
ros2 run recycle_control_master control_master
```
