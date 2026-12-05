# control/ — Control Master (움직이는 쪽)

| 패키지 | 노드 | 내용 | launch |
|---|---|---|---|
| [`recycle_control_master`](recycle_control_master) | `control_master` | DRIVE·PICK (차체 정렬·VLA 접근·팔)·PLACE·RETRY action 서버, `/cmd_vel`·heartbeat 유일 발행자, 팔–바퀴 인터록 | `mission.launch.py` |
| [`recycle_manipulation`](recycle_manipulation) | `arm_task_server` | `/arm_task` (IK → 궤적), 빈손 판정·`/manipulation/holding` | `robot.launch.py` |
| [`recycle_vla`](recycle_vla) | `vla_adapter`, `vla_recompute` | VLA 출력 검사·변환 (`/vla/enable` 창, 원출력 기록) | `vla_adapter.launch.py` |
| `recycle_navigation` (아직 `../recycle_navigation`) | `scan_filter` 등 | Nav2 설정·지도·AMCL 보조 — 팀원 브랜치 머지 뒤 이 폴더로 옮김 | `navigation.launch.py` |

설계 대응: DRIVE·PICK·PLACE·RETRY 실행. 모든 명령은 `../recycle_safety_gate` (안전 필터) 를 지난다. 전체 지도는 [../README.md](../README.md).
