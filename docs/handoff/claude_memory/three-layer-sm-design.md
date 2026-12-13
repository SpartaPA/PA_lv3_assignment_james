---
name: three-layer-sm-design
description: "사용자와 합의한 미션 3계층 State Machine (상위 4·중위 7·하위 Action) — 그림·설계 문서 위치, 지금 FSM 과의 대응, 코드 미반영"
metadata:
  node_type: memory
  type: project
  originSessionId: da5897b5-4c97-471a-890e-0db82bcf4d30
  modified: 2026-12-04T10:24:27.849Z
---

2026-12-04 합의 (아직 코드 바꾸지 말라고 함 — 바꿀 땐 계획 보고 먼저):
- 상위: IDLE / RUN / COMPLETE(success·no_target·cycle_limit·hold) / ERROR
- 중위 7: PreSearch(처음 한 번 수거함 위치) · Search · PlanPath · TrackingPath (둘은 목표만 바꿔 물체 앞/수거함 앞 재사용) · Pick · Place · Recover. **Verify 상태 없음** — 각 Task 마지막 동작이 결과 검사, 실패 → Recover (원인별로 PlanPath/Search/Pick 재시작, 한도 초과 → ERROR)
- 하위 Action 과 코드 상태(✅/◐/✗)는 그림에 정리. 새로 만들 것: OBSERVE_POSE, FIND_BINS, SELECT_RETRY. 일부만: CONFIRM_IN_BIN, FOLLOW_PATH(실물 Nav2), COMPUTE_PATH, DETECT_ITEMS, STORE_BIN_POSES, CLASSIFY_FAILURE, APPROACH_PREGRASP, ARRIVE_CHECK
- State = 논리 상태, ROS 노드로 쪼개는 게 아님 (mission_manager 안 FSM 구조 변경)

지금 FSM 대응: IDLE→IDLE, SEARCH→Search, STANDOFF·TO_BIN 주행→PlanPath+TrackingPath, REOBSERVE+FINAL_MOVE+PICK→Pick, PLACE+VERIFY→Place, RECOVER→Recover, DONE→COMPLETE, CONFIG_ERROR→ERROR, PreSearch 는 신규.

파일: ~/Downloads/recycling_robot_state_machine_v2.{png,svg} (상위·중위), recycling_robot_action_layer.{png,svg} (하위+코드 상태), recycling_robot_three_layer_state_machine_design.md (사용자 측 초안, 의류·전자제품 등 일반 템플릿 문구 섞임). 관련: [[review-1204-state]]

**2026-12-04 PR1 올림: #54** refactor/mission-three-layer (워크트리 scratchpad/wt-3layer, 커밋 0b63f1f). 구조 재구성 + stations 삭제, verify_method·bin_path_method 옵션 보존, MissionStatus task/action/path_goal, Recover 실패→ERROR. 컨테이너 시험 통과, Isaac·실물 미시험. 다음: PR2 PreSearch·OBSERVE_POSE → PR3 SELECT_RETRY → PR4 CONFIRM_IN_BIN(bin_region)·실물 Nav2(nav2_approach). 남은 stations 참조: sim/make_mission_params.py, sim/say.py, record.launch floor_regions. 빌드 스크립트: scratchpad/wbuild.sh (SRC= NAME= TEST=1).

**2026-12-04 #54 에 이름 변경 커밋 a3214a4** (팀 md `~/Downloads/recycling_robot_master_state_task_architecture.md` 이름: Task = SEARCH/DRIVE(OBJECT|BIN)/PICK/PLACE/FAIL/RETRY, PreSearch 는 IDLE 시작 처리로, MissionStatus.drive_target). 사용자: md 처럼 mission/perception/control **3 master 노드 완전 분리(A안)** 원함 — #54 머지 후 시작. 3명 검토(설계·DA·안전) 결과: DA 는 발제에 구조 점수 없음(project3overview.md:690) 경고, 안전은 분리 시 R1~R11 필수(Control 만 /cmd_vel, Control 이 /safety/estop 직접 취소, 팔–바퀴 인터록 코드로, Mission 생존 감시, goal lease, carrying 플래그). 재추정 약 18~20h.
**mock 회차 시험법:** scratchpad/mock_cycle.sh + fake_objects2.py (컨테이너 /root/ 에 복사, `bash /root/mock_cycle.sh <ws> <out> [1=잡음|0=빈손]`). mock 그리퍼는 항상 빈손 → manipulation empty_threshold -1 로 우회, vlm_select.enabled false, require_scan false, pet.bin_pose 임시. arm HOME 결과 문구도 "운반 자세" (버그 아님).

**2026-12-05 A안 진행:** #54 머지됨 (develop bd31e47). 브랜치 feat/three-masters (worktree scratchpad/wt-masters), 명세 scratchpad/masters_spec.md. 1단계 커밋 73c0adc push (perception_master + action 6·msg 3 정의, mock 통과). 2단계 control_master+R1~R11 진행 중, 3단계 mission_master 정리·launch·문서, 그 뒤 검토자(DA) + PR. mock: scratchpad/mock_cycle_masters.sh (MASTERS=container|process).
2단계 커밋 dbd0d1b push (control_master, R1~R11, mock·안전 T1/T2/T4/T6 통과, 노드 이름 mission_master/perception_master/control_master). 3단계 진행: mission Task 클래스(TaskBase·MissionContext·StageRecorder), RetryPolicy(md 4.7), VLA 기록 취소 시 유실 수정, REJECT 사유 전달, footprint 판단, 문서. 그 뒤 검토자(DA) → PR.
**2026-12-05 PR #59 올림** (feat/three-masters, 커밋 73c0adc·dbd0d1b·487d7b8·1ca9266). 3 master 분리 + R1~R11 + RetryPolicy(든 채 DRIVE_BIN, ERROR 전 팔 CARRY, MASTER_LOST 2~6 s) + E-stop 해제는 Gate reset 만. mock·통합·안전 시험 통과, 실물·Isaac·VLA·Nav2 경로 미시험. 옛 mission_manager: yaml 은 launch 거부. 머지 후 할 일: overview HTML 갱신, 실물 첫 시험(인터록 임계·VLA·Nav2).
**2026-12-05 리패키징 c8c6bab (#59)**: 사용자 결정 = 4 패키지 (recycle_mission_core / recycle_perception_master / recycle_control_master / recycle_mission=mission_master) + Task 별 폴더. 노드·실행 파일·플러그인 이름 유지, --packages-up-to recycle_mission 이 넷 다 빌드. 시험 369 동일·mock·통합·안전 통과. 다음: docs/team_guide.md (폴더·공지·미션/VLM/VLA bash) + 낡은 문서 정리 진행 중. 조사 사실 scratchpad/usage_facts.md.
**2026-12-05 #59 머지됨 (develop 25c22e6).** 메인 폴더는 feat/three-masters (+ todo.md 사용자 미커밋, 백업 scratchpad/todo_user.patch). ros2 묶음 폴더 1차분 진행: 브랜치 refactor/ros2-groups (worktree scratchpad/wt-groups) — common/(interfaces·kinematics·mission_core), mission/, perception/(3), control/(control_master·manipulation·vla) 만 이동. 사용자 지시: **남의 브랜치는 정리하지 말 것, 영향 없을 때만.** 팀원 작업 중 = bringup·description·hardware·navigation·safety_gate (SangHwaKim09 real-nav-pa05·hw-arm-return-on-stop, JuneKunst gate-stream-trajectory), sim/ (overview-scan: p3_assets·say.py·say_real.sh, sim-act-data: run.sh·recycle_scene) → 이 영역 이동·Isaac 수정은 그들 머지 뒤. project3/ 요구는 무시 (사용자).
**2026-12-05 PR #60** refactor/ros2-groups (worktree scratchpad/wt-groups, 커밋 caffcc8 README + 8e6177c 이동): 1차분 common/mission/perception/control 10 패키지 이동, 시험 전후 동일. 2차분(navigation·safety_gate·bringup·description·hardware·third_party·firmware → control/·safety/·platform/) 과 Isaac 바닥 수거 수정은 팀원 브랜치 머지 뒤. sim/README.md:134 경로도 그때.
**2026-12-05 PR #60 전체 이동 완료** (사용자: "구조는 한 번에 다"): 커밋 caffcc8·8e6177c·b6ab9f4. ros2/ = README + common·mission·perception·control·safety·platform(third_party·firmware). 시험 전후 동일. 메인 폴더 = refactor/ros2-groups (+ todo.md 미커밋, 백업 scratchpad/todo_user2.patch). 팀원 브랜치 rebase 필요 목록은 PR #60 본문. 남은 것: Isaac 바닥 수거 수정 (sim/, 팀원 브랜치 머지 뒤).
**2026-12-06 #60 머지됨 (develop 589b5f5). 메인 폴더 = develop (+ todo.md 미커밋, 백업 todo_user3.patch).** PR #61 feat/integrated-launch (worktree scratchpad/wt-launch, 2c1504c): pi_all.launch.py·laptop_all.launch.py (recycle_bringup) + tools/real/collect.sh. 말 명령 창은 SangHwaKim09 feat/overview-scan 의 sim/say_real.sh (PR 없음, #60 경로 수정 필요 — 사용자에게 전달 요청). safety_gate → platform/ 이동은 사용자 중단 (미결). 팀 공유 그림 artifact https://claude.ai/artifact/8TEcR3xpuTfsHy8ByJWUMz (ros2 폴더 지도).
**2026-12-06 #61 에 domain_id (기본 11) 고정 추가 (37f18da).** GroupAction(forwarding=False) 은 ResetEnvironment 를 하므로 안쪽에서 env 를 다시 걸어야 함 (함정). 말 명령 창은 팀원 say_real.sh 와 겹쳐 보류 (사용자), 시험 사본은 원복.
**2026-12-06 사용자 결정: ROS_DOMAIN_ID 는 각자 실행 터미널 값을 자동으로 (없으면 11), launch 강제 금지** → #61 ad36258. domain_id:= 는 선택 덮어쓰기.
**2026-12-07 PreSearch 노드화 승인** (사용자): 브랜치 feat/presearch-bin-tags (worktree scratchpad/wt-presearch, develop ec57980), 명세 scratchpad/presearch_spec.md. bin_tag_detector 노드 + SearchObject BINS + mission PRESEARCH Task. 못 찾으면 지난 태그 결과 → yaml 순. 시험 통과하면 검토자 1명 → 커밋·push·PR 까지 승인됨. Isaac 바닥 수거 수정(wt-isaac)은 사용자 지시로 보류. PR #83 (태그 실측 0.100/50 mm) 올림.
**2026-12-07 PreSearch 작업 중단 (사용자 지시).** 이유: JuneKunst PR #90 (feat/live-bin-tags, #89 위) 이 같은 기능 (bin_tags 노드 → /recycle/bins, mission bin_source live, 둘러보기 없음, 태그 상수 옛 48 mm/0.0975). wt-presearch 에 미커밋 코드 39 파일 남김 (빌드·mock 시나리오 진행 중이던 상태, 문서 미작성). 방향 결정 대기 (추천: #90 위에 PRESEARCH 둘러보기+대체만 얹기).
**2026-12-07 시뮬레이션 ACT 작업.** PR #103 fix/isaac-floor-pickup (경기장·팔 토크 4.1 N·m·sim/assets 복사) 올림. 그 위 브랜치 sim/act-mission (worktree scratchpad/wt-simact, 명세 scratchpad/simact_spec.md): console.sh --act 로 VLM→미션→ACT 집기 연결, PR 제목에 [시뮬레이션 전용]. 이 PC 중계·안내서 ~/dockerWorkspace/act_bridge (RUNBOOK.md). 측정: 앞면→물체 중심 8 cm 미만 카메라 밖, 8~11 cm 60~75 %, 누움은 10~11 cm 만 → 권장 10.5 cm ±1, grasp_cell ≈ 0.18. 원인: 시뮬레이션 팔 effort 1 N·m, act_runner LIMITS 가 pa22 값, act_runner 279줄 시작 로그 버그(develop, 미수정). PreSearch 는 JuneKunst #90(bin_tags) 가 develop 에 안 들어감 (base 잘못, 사용자: 다른 사람이 함 → 보류).
