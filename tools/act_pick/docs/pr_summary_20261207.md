# ACT 집기 작업 PR 정리 (2026-12-07)

ACT 집기 작업은 PR 7개로 나뉘어 있습니다. 그중 3개(#63~#65)는 열린 PR 위에 쌓은 후속 PR입니다.
팀원 PR 2개(#61, #62)도 함께 merge합니다. 개인 작업 도구(`tools/remote`, 밤샘 스크립트)는 #58을 닫을 때 정한 대로 레포에 올리지 않습니다.

## 한눈에 보기

| PR | 내용 | base | 상태 (12-07) |
| --- | --- | --- | --- |
| [#52](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/52) | ACT 학습 계획, 영점 변환·정지 구간 자르기, 실기 요약 | develop | merged |
| [#55](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/55) | Safety Gate 스트림 여러 점 궤적 + 팔 모터 프로파일 launch 인자 | develop | merged (폴더 이동 충돌 해소) |
| [#56](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/56) | papimon 실행 옵션, 끊김 없는 스트림 접근, 실물 자동 시연기 | develop | merged |
| [#57](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/57) | 시뮬 ACT 학습 데이터 장면 + 자동 시연 수집기 | develop | merged |
| [#63](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/63) | ACT 접근 + IK 마무리 하이브리드, 자동 시연기 확장, 그리퍼 옵션 통일 | develop | merged |
| [#64](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/64) | 시뮬 수집기 눕힌 물체·정책 평가 모드, 카메라 압축 중계 | #57 | #57로 merge → [#66](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/66)으로 develop merged |
| [#65](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/65) | LeRobot 변환: 도착 후 유지 프레임·state 잡음·복제 | #52 | #52로 merge → [#67](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/67)으로 develop merged |
| [#61](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/61) (팀원) | 실물 한 줄 실행 launch(pi_all·laptop_all), collect.sh | develop | merged |
| [#62](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/62) (팀원) | pa05 수동 집기, 전체 스캔, 팔 둘러보기, 바닥 물품 피하기 | develop | merged (act_runner.py A 방향 정리) |
| [#68](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/68) | control_master Release 빌드 링크 실패 수정 (tf2_geometry_msgs 포함) | develop | merged |
| [#69](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/69) | 액션 결과를 OpenCR 부저로 (/recycle/buzzer) | develop | merged |
| [#70](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/70) | 부저를 차례로 울리기 (BuzzerQueue, 같은 값 n번 = n번 울림) | develop | 열림 (merge 대기) |
| [#71](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/71) | 물체 지도 (ObjectMap): map 좌표 기억·확정·집은 자리 지움 + 종류별 등록 부저 | #70 | 열림 (#70 다음) |

## PR별 내용과 시험 결과

**[#55](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/55) Safety Gate 스트림**
- 스트림 한 걸음에 여러 점 궤적 허용(`stream.max_points`, 실물 설정 12)
- launch 인자: `safety_params`, `safety_stream_hardware`, `arm_profile_acceleration`, `arm_profile_velocity` (기본 7/80, 실물 시험 40/100)
- 실물 캔 집기 전체 11.5 s 성공 (2026-12-04)

**[#56](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/56) act_runner papimon 옵션 + 자동 시연기**
- `--joint-offset 0.822,-0.788,-0.764,-0.072`: 팀 ACT 모델 로봇과 papimon(URDF) 영점 차이
- `--stream` 계열: 0.2 s마다 chunk 1.2 s 분량을 궤적으로 교체해 접근이 끊기지 않음
- `auto_demo.py`: Lens-0 박스 + 손목 깊이 → URDF IK → 최소 저크 궤적. 손 시연 없이 데이터 수집

**[#63](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/63) ACT 접근 + IK 마무리 (#56 후속)**
- `ik_finish.py`: ACT가 근처까지 오면 물체를 다시 재고, URDF IK로 사전자세를 지나 잡기 끝점까지 한 궤적으로 이동
- `act_runner.py`: `--ik-finish`, `--lift-z`(수직 들기), `--lying`, `--record-episode`(실행 중 에피소드 저장)
- `auto_demo.py`: 눕힌 물체, 내려놓기 영역, 연속 시연
- 그리퍼 옵션을 #62와 같게: `--gripper-dir`, `--gripper-limits` (`--gripper-open-sign`은 옛 명령용 별칭, = −dir)
- 실물 하이브리드 (2026-12-05): 세운 캔 3/3, 세운 PET 1/1, 세운 종이팩 1/3, 눕힌 캔·PET·종이팩 각 1/1
- 실물 자동 시연 (2026-12-05): 86회 중 83회 성공 (캔 33, PET 28, 종이팩 25)

**[#57](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/57) 시뮬 ACT 데이터 장면 + 수집기**
- `act_data` 장면(바닥 고정, 팔 강성 200), 바닥 텍스처 랜덤화, 손목 카메라 크래시 수정
- 세운 캔 5/8 수집 성공 (2026-12-04)

**[#64](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/64) 시뮬 평가 모드 (#57 후속)**
- `collect.py --lying-down`, `--eval-cmd`로 정책 폐루프 평가
- `compress_relay.py`: 시뮬 카메라를 압축 영상으로 바꿔 실물용 act_runner를 그대로 실행
- 정책 오차: 오프라인 1 cm 미만, 폐루프 2~5 cm

**[#52](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/52) 학습 준비**
- 학습 계획 문서, `episodes_to_lerobot.py --joint-offset`·`--trim-idle`, 실기 요약 스크립트

**[#65](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/65) LeRobot 변환 보강 (#52 후속)**
- `--hold-frames`: 도착 뒤 정지 학습. 시뮬 오프라인 지나침 0.21 → 0.016 rad
- `--state-noise`, `--copies`: state로 목표가 새어 정책이 카메라를 무시하던 문제 대응
- 영점 이동은 #52의 `--joint-offset`을 그대로 씀 (중복 구현 제거)

**팀원 PR**
- [#61](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/61): 실물 한 줄 실행 launch(pi_all·laptop_all)와 collect.sh
- [#62](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/62): pa05 수동 집기, 전체 스캔, 팔 둘러보기, 바닥 물품을 Nav2 장애물로, `act_pick_server.py`

## 충돌과 정리 방향

**#55 ↔ develop (해소)**
- 원인: develop의 #60이 ros2 패키지를 묶음 폴더로 옮김 (`ros2/recycle_safety_gate` → `ros2/safety/recycle_safety_gate` 등)
- 조치: develop을 #55 브랜치에 merge(377ba96). 내용은 그대로, 경로만 새 폴더로. force-push 없음

**#62(팀원) ↔ #56/#63 `tools/act_pick/act_runner.py` (A 방향으로 정리)**
- 두 PR이 `--joint-offset`을 따로 만들었고, 내부 계산 기준이 정반대
    - #62: 관절값을 받을 때 +offset → 학습 로봇 기준으로 계산 → 보낼 때 −offset
    - #56/#63: 이 로봇(URDF) 기준으로 계산, 정책 입력에만 +offset, 정책 출력에서 −offset
- 그대로 합치면 옵션 중복으로 시작 즉시 에러, 고쳐도 offset이 두 번 더해짐
- 결정(A): 영점 계산은 #56/#63 방식 유지 (`ik_finish`의 URDF IK와 같은 기준). 그리퍼는 #62의 `--gripper-dir`, `--gripper-limits`를 가져옴(ae800ab)
- 사용법은 같음: `--joint-offset` 값의 뜻(학습 로봇 − 이 로봇)이 두 PR에서 같아 pa05 명령줄도 그대로
- 팀원 `act_pick_server.py`는 자체 영점 처리를 쓰고, act_runner에서 가져다 쓰는 이름(`Server`, `clamp_check`, `env_vector`, `infer_class`, `CARRY_POSE`, `JOINTS`, `ACT_PY`, `LENS_PY`)은 그대로 있음

**쌓은 PR끼리 겹침 (충돌 아님)**
- #52/#65, #56/#63, #57/#64는 후속 PR이라 같은 파일을 건드림

**부저·물체 지도 (12-07 오후)**
- [#69](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/69):
  - control_master: Drive·Pick·Place·Recover 액션이 끝날 때 `/recycle/buzzer`로 결과를 울립니다. 성공은 1, 취소는 0, 실패는 3입니다.
  - act_pick_server와 act_runner도 같은 값으로 울립니다.
  - recycle_hardware가 이 토픽을 받아 OpenCR `sound`(주소 50)에 씁니다.
- [#70](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/70):
  - 멜로디가 울리는 중에 레지스터를 다시 쓰면 소리가 깨지던 문제를 고칩니다.
  - BuzzerQueue로 차례로 울리며, 소리 사이는 0.2 s 띄우고 최대 16개까지 쌓습니다.
  - 단위 시험 4개.
- [#71](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/71):
  - 예전 관측 묶음은 스캔마다 비우고, 1번 보여도 후보가 되고, 가까운 물체가 합쳐지고, 집은 물체가 남는 문제가 있었습니다. 이를 map 좌표 물체 지도로 바꿉니다.
  - 확정 조건은 3 프레임 이상, 퍼짐 4 cm 이하입니다. 관측은 거리에 따라 무게를 줍니다.
  - SPOT_EMPTY가 성공하면 지도에서 지웁니다.
  - 규칙 SELECT와 Nav2 장애물(scan_items)이 지도를 씁니다.
  - 확정 부저는 캔 0×2, 페트 0×3, 종이팩 0×4이고, 수거함 등록은 1×2입니다.
  - 시험: test_object_map 9개, test_perception_master 6개 통과.

## merge 결과와 확인한 것

develop 최종: `98fdc48` (#69 merge). 열린 PR은 #70과, 그 위에 쌓인 #71입니다.

1. #57 → #64 → #52 → #65 merge. `gh pr edit --base`가 GitHub GraphQL 오류로 조용히 실패해 #64·#65는 위 PR 브랜치로 들어감 → 같은 브랜치로 #66·#67을 다시 열어 develop에 merge. 이후 base 변경은 REST API(`gh api -X PATCH …/pulls/N -f base=develop`)로 함
2. #68 (Release 링크 수정) → #55 → #56 → #63 → #61 merge
3. #62: develop을 merge하며 act_runner.py를 develop(A 방향) 기준으로 정리(4f2fafd) → merge

확인
- 합친 상태 PC Release 빌드 17개 패키지 통과, Safety Gate 테스트 33개 통과(1개 skip)
- 팀원 `act_pick_server.py`가 act_runner에서 쓰는 이름·시그니처 그대로
- develop 자체가 Release 빌드에서 `control_master` 링크 실패(#59/#60에서 들어옴) → #68로 수정
- **남은 문제 (#62, 팀원)**: `tools/overview_scan/tests/test_overview_scan.py` 2개 실패 (`test_pick_vantages_uses_tags_and_avoids_items`, `test_analyze_merges_two_views`). 12-05 커밋부터 실패, 로봇 빌드 경로와는 무관. 팀원 확인 필요
- **남은 문제 (#61)**: `pi_all.launch.py`는 #55의 새 인자(`safety_stream_hardware`, `arm_profile_*`)를 넘기지 않음. 스트림 시험은 `robot.launch.py`로 직접 띄움

- **남은 문제 (develop)**: `recycle_mission`의 `test_mission_hold` 2개가 실패합니다 (`/joint_states` 팔 관절 없음 → arm_task goal 거부). develop `98fdc48`에서 그대로 재현되며, #71과는 무관합니다.
- **팀원 브랜치**: `lens-profile`에 develop에 없는 커밋 2개가 남아 있습니다.

papimon:
- `b5fe677` 빌드는 끝났습니다 (17개 패키지, 38분). 폴더 이동 때문에 이전 `build/`와 `install/`을 지우고 처음부터 빌드했습니다.
- 지금은 `98fdc48`(#69 포함)로 올려 바뀐 부분만 다시 빌드하고 있습니다.
- 불필요한 데이터는 PC `~/papimon_backup/20261207`에 백업한 뒤 지웠습니다. 디스크는 95% 사용 중입니다.

## 로봇 시험 요약

준비
- papimon 전원·배터리 확인 (12-05 23:24 OpenCR 피드백 끊김 → 배터리 교체로 해결)
- PC↔papimon: CycloneDDS, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, `ROS_STATIC_PEERS`=상대 IP, domain 27. IP는 DHCP라 매번 확인
- papimon bringup (스트림 Gate):
  `ros2 launch recycle_bringup robot.launch.py safety_params:=$HOME/recycle_cfg/safety_gate_stream.yaml safety_stream_hardware:=true arm_profile_acceleration:=40 arm_profile_velocity:=100`
- 그리퍼 닫힘 값은 그날 직접 닫아 읽어서 `--gripper-closed`에 넣기

실행 (PC, 하이브리드)
```
python3 tools/act_pick/act_runner.py --command "캔을 집어" --execute \
  --joint-offset 0.822,-0.788,-0.764,-0.072 --gripper-closed <닫힘 값> --gripper-dir -1 --open-span 0.024 --wait-data 30 \
  --stream --stream-traj 1.2 --stream-period 0.2 --stream-step 0.25 --stream-min-dur 0.12 --vmax 1.6 --speed 2.5 \
  --no-aim --return-direct --ik-finish --no-think --converge-tol 0.08 --stream-calm 0.3 --lift-z 0.05
```
- 눕힌 물체: `--lying --ik-switch 0.15`
- 비스듬한 종이팩: `--finish-lateral 0.02 --finish-radius 0.022`

주의
- 깊이 영상은 측정 순간에만 구독 (계속 구독하면 Wi-Fi가 차서 컬러 영상이 늦게 옴)
- 데이터·bag은 PC에 저장 (papimon SD 카드 95% 사용, 남은 공간 약 740 MB)
- bringup을 ssh로 끌 때 `pkill -f "[r]os2_control_node"`처럼 대괄호 패턴 사용
- 맥에서 학습한 ckpt는 `config.json`의 `"device": "mps"`를 `cuda`로 바꿔야 PC에서 실행됨
- 첫 시험은 `--speed`를 낮추고, 손은 E-stop 위에

## 학습 진행 상황
- 실물 자동 시연 76개를 LeRobot 데이터셋으로 변환함 (`~/act_pick_data/lerobot/real1205_auto`)
  - 6개는 검증용으로 제외 (`real1205_auto_holdout.txt`)
  - 변환 설정: 팀 모델 영점으로 이동, `--hold-frames 15`, 관절 1~4만 학습(`--arm-only`), `--zero-gripper-state`
- 맥 학습은 아직 시작 안 함: PC에서 맥에 접속할 수 없음. 맥에서 `lv3-pull real1205_auto` 후 팀 ckpt에서 이어 학습해야 함
