---
name: review-1204-state
description: "2026-12-04 코드 리뷰 결과와 진행 상태 — 다음 세션은 여기서 이어감 (vlm_verifier 수정 미커밋, 설계 항목 순서)"
metadata:
  node_type: memory
  type: project
  originSessionId: da5897b5-4c97-471a-890e-0db82bcf4d30
  modified: 2026-12-04T10:21:26.196Z
---

12-04 develop = 623426b (#47 패키지 이름 recycle_hardware·recycle_description, #48 dxl-check). 메인 폴더는 develop(b25908c, 오래됨) + todo.md 미커밋 수정(20절 갱신, 사용자 요청으로 PR 안 함).

**미커밋 수정:** scratchpad/wt-vlm-startup (브랜치 fix/vlm-verifier-startup, 623426b 기준) — vlm_verifier 가 지워진 on_check 를 서비스로 등록해 시작 즉시 죽던 치명 버그 수정 + crop 촬영 시각 TF + test_node_callbacks.py. 컨테이너 pytest 46 passed. commit 은 권한 검사에 막힘 (사용자가 "PR 까지" 명시해야 통과).

리뷰(검증2·안전2·DA) 확인된 남은 것, 사용자 승인 "제안대로 다 고치자" (12-04):
1 실물 탐지기 없음(후보 0 → 매번 hold) — region_item_detector 바닥 수거 구역 상시 + 실물 영역 yaml [설계]
2 높이 구간 시뮬 치수(project3_arena.yaml height_classes, 종이팩120→can, 눕힘→unknown) → 실물 값 + 폭/VLM 로 종류 [설정+작은 설계]
3 PICK 이 누운 물품 기준(pitch 90, z 0.025) — 세운 물품 분기 필요 (drop_upright_* 재사용) [설계]
4 VERIFY 가 수거함 안 안 봄(search 모드) → bin_verify_pose + bin 영역 [설계]
5 실물 odom 직선, bin_pose 비어 있음, bin_frame odom → use_nav2·map [설정+설계]
6 VLA: upstream 모델 vs ACT(tools/act_pick, 미션 밖) 결정 필요
7 Nav2 launch 두 갈래(bringup 은 scan_filter 없음, recycle_navigation 은 az 3.5 > Gate) 8 wifi_relay 가 액션·heartbeat 안 옮김
9 README 실물이 raw 깊이 Wi-Fi (localizer:=false 필요) 10 drive_speed 실물 기본 0.26(시뮬값)
11 replay_check stamp 0 팔 명령 놓침 (t if t else _bag_t) 12 region_item_detector 입력 검사·시각 역행 시 영구 정지
13 명세 v1 미고정, main·project3/·contributions.md 비어 있음
권장 순서: 작은 것(11,12,9,10) → 1 → 4 → 3 → 5 → 6 결정. 설계 항목은 계획 보고 후. 토큰 부족 → 에이전트 최소화.


## 진행 (압축 후, 2026-12-04)
- PR #50 fix/vlm-verifier-startup (vlm_verifier on_check 복구) 올림
- PR #51 fix/review-small-1204: 9·10·11·12 (drive_speed real: 덮어쓰기, replay stamp 0, region 검사·역행, README Pi/노트북) 올림
- 남은 것: 설계 1→4→3→5 계획 보고 후 진행, 6 VLA 결정 대기
- 1번 실물 바닥 탐지: worktree scratchpad/wt-floor (feat/real-floor-detector, base a08ee83) 구현·시험 완료(305 중 2 실패=scipy), **미커밋** — 서브에이전트 commit 이 분류기에 막힘. 사용자가 직접 올리거나 "floor 브랜치 PR 올려" 대기. commit/PR 본문: scratchpad/floor_commit.txt, floor_pr_body.md
  - project3_arena_real.yaml 바닥 영역 1개, 높이 경계 carton ~0.1175 / can ~0.145 / pet ~0.220 (95백분위라 낮게 잡힘), 수거함 TODO
  - 남은 설계: 누운 물체 unknown → VLM 응답에 종류 넣기 필요 (지금은 class_mismatch 보류)
- (12-04 새 세션 확인) #50·#51 머지됨, 1번은 PR #53 OPEN 으로 올라감, 팀원 #52 act_pick OPEN
- 수거함 실측 안내함: bin_pose = 로봇이 서는 자리(수거함 중심이 base_footprint 왼쪽 0.24 m, 바퀴축 선), robot.launch + recycle_bringup navigation.launch + teleop(speed 0.1) + tf2_echo map base_footprint. 결과 대기
- VLA 추천 전달: upstream VLA 접근 역할 유지 + 손목 영상 접근 재학습, 허용 오차 15→30 mm, ACT 는 미션 밖 집기 실험. 사용자 결정 대기
