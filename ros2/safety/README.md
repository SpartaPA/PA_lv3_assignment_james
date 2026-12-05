# safety/ — Safety Gate (어느 Master 에도 속하지 않는 마지막 필터)

| 패키지 | 노드 | 내용 | launch |
|---|---|---|---|
| [`recycle_safety_gate`](recycle_safety_gate) | `safety_gate` | 모든 바퀴·팔 명령의 마지막 필터: 속도·관절 한계·충돌·E-stop·heartbeat | `robot.launch.py` |

설정: `recycle_safety_gate/config/safety_gate.yaml` . 바퀴 속도 상한은 `robot.launch.py` 가 `../platform/recycle_bringup/config/drive_speed.yaml` 에서 읽어 넣음 (Nav2·mission 과 같은 파일).
설계 대응: 7절 (Safety Gate 는 Master 밖). 전체 지도는 [../README.md](../README.md).
