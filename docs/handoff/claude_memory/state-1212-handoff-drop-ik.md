---
name: state-1212-handoff-drop-ik
description: 12-12 저녁 인계 — 새 브랜치 feat/solo-drop-ik (PR #142, IK 넣기), PR #141, 무인 ACT 수집 12 개, 누운 물체 0, 다음 할 일 (다음 세션 시작점, 계정 전환 전)
metadata:
  type: project
---
2026-12-12 저녁, 사용자가 다른 계정으로 넘어가 개발 재개 예정. 인계 문서: docs/handoff_20261212_pa3.md **8 절**.

**브랜치**
- `feat/solo-drop-ik` (새로, 사용자 지시 "feat/my-integration 에서 새로 따"): my-integration + origin/feat/solo-vlm-instruction merge + IK 넣기(e7d61c0). Draft PR SpartaPA/PA_lv3_assignment_james#142 (base feat/my-integration). 받을 브랜치는 이것 하나. lv3.sh SOLO_BRANCH 기본값도 이것.
- `feat/my-integration`: Draft PR #141 (→ develop, Draft #127~#134 merge 포함). 다른 팀원이 pa05 용 d08763a 를 같은 브랜치에 push 했음 (merge 0cd22bb).
- 작업 worktree: 이 세션 scratchpad/wt-ik (feat/solo-drop-ik). 옛 세션 wt-solo 는 feat/solo-vlm-instruction.

**IK 넣기 (mission_node.cpp)**: 패드 가운데(손끝−3 cm)를 수거함 안 가운데(태그−bin_depth/2=0.10)에, drop_height 0.25, 손목 수평 우선, clampArm 한계, 안 닿으면 안벽 drop_margin 0.045 안까지. 원인 = pa05 drop_near 가 캔을 로봇 앞 0.19 m 에 떨굼 + 차체는 태그 0.355 m 까지만 → 테두리. 빌드·FK 대조(0.04 mm) 끝, **실물 미확인**, 배포(solo_setup) 안 함.

**ACT 수집**: DONE(placed) 12 (can 7·pet 4·carton 1, 전부 세움). 누운 물체 0 (손가락 가림·손목 미회전·굴러감 추정). train_real_v6.sh prepare 패턴 버그 수정(이 브랜치에 포함). 학습은 사용자가 "이따가".
메인 폴더(feat/my-integration)에 train_real_v6.sh 같은 수정이 미커밋으로 남아 있음 (브랜치 전환 시 충돌 가능 → 버리거나 stash 는 사용자 판단).

**12-12 저녁 2:** develop merge 11b71db + ddc869a(presearch 한 번만·Lens 대상 항상 ACT·vlm_snap_radius 0.1) push, PR #142 base=feat/my-integration. ~/lv3.sh: arm_speed 0.6·scan_arm_speed 0.8·SCAN_LOW 기본 1. Pi 디스크 100%·OpenCR feedback lost 1 회(원인 미확정).
**12-12 19:30:** PR #142·#144(pa05 ik_finish 누운 물체·세운 물체 0.20 m 미만 too close) feat/my-integration 에 merge. 메인 폴더·Pi 모두 feat/my-integration c83ddfd, Pi colcon 빌드 18 개 통과(디스크 94 MB 남음), ~/lv3.sh SOLO_BRANCH → origin/feat/my-integration (백업 .bak_1212_myint), solo_setup 빌드 끝.
**다음**: solo_setup → "캔 버려줘" 로 IK 넣기 실물 확인 → 세운 물체 30+ 수집·학습 → 누운 물체 --dry 진단.
[[code-state-1212]] [[env-sub-current-user]] [[state-1211-solo-run]]

**17:30 추가 (사용자 "할 수 있는 건 다 해줘")**: pa3 노트북에 solo_setup 배포 끝 (origin/feat/solo-drop-ik, mission_node 에 IK 넣기 확인). ~/lv3.sh SOLO_BRANCH 기본값 → feat/solo-drop-ik (백업 ~/lv3.sh.bak_1212_dropik). 메인 폴더를 feat/solo-drop-ik 로 전환 (wt-ik worktree 제거, train_real_v6.sh 중복 수정 버림; todo.md·relocalize.py 미커밋은 그대로). 저장소 tools/real/lv3.sh 는 팀원 d08763a 로 기본값 pa05(DOMAIN 55) — pa3 에서 cp 하면 안 됨 (인계 문서·PR #142 에 경고, 3b05419).
남은 것은 전부 실물/사용자 몫: 미션 "캔 버려줘" 로 IK 넣기 확인, 세운 물체 수집 30+, 학습, 누운 물체 --dry.
