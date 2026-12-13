---
name: sim-align-1212-state
description: "12-12 저녁 시뮬(lv3_sim)을 james feat/solo-drop-ik 로 맞춤 — 커밋 없이 작업트리만, 백업 위치, solo 시뮬 실행법, 실물 끝나면 회차 돌리기 대기 (다음 시뮬 세션 시작점)"
metadata:
  node_type: memory
  type: project
  originSessionId: 264a0261-288d-4cb4-86e1-7ad40129d714
  modified: 2026-12-12T09:29:44.822Z
---

2026-12-12 저녁 사용자 지시 "james 코드 기준으로 시뮬 동일하게".

- lv3_sim HEAD 는 그대로 29f9442 (sim/pa3-bin-tags), **커밋·stash 없음**. 작업트리만: sim/ 밖 = james `feat/solo-drop-ik` 와 파일 동일 (diff 확인), sim/ = 그 브랜치 sim 변경 + 기존 미커밋 시뮬 수정 3-way 병합. 시뮬 전용 tools/panorama 는 남김. sim 브랜치에만 있던 pa3 ros2 커밋(only_when_still·arm_look_timeout_margin_s·amcl_set_initial_pose 등)은 james 에 없어 빠짐.
- 백업: 세션 scratchpad `/tmp/claude-1000/-home-pa3-git-RealPJ3-lv3-sim/264a0261-.../scratchpad/` 의 wip_tracked.patch·wip_untracked.tgz·wip_full_sim_tools.tgz (재부팅하면 사라짐). 컨테이너 /root/solo_data_bak_1212 (시뮬 solo data).
- 빌드 끝: 컨테이너 /root/lcy_sim_ws (팀), /root/solo_ws (= james solo/ 와 동일, IK 넣기 포함).
- 새로 함: sim/solo/bin/ros2 (비어 있던 래퍼 — recycle_solo 노드에 solo_sim_params.yaml 붙임), run.sh solo 미션 인자 = ~/lv3.sh solo_mission (bt_xml·drop_near_reach 0.33 등), solo 미션은 ACT 서버 뜬 뒤 시작, solo 면 act_handover 안 띄움, bin_approach_deg 0 (시뮬 수거함 +x 벽).
- 실행: `SIM_STACK=solo COMMAND="캔 버려줘" sim/run.sh --scenario p3_pa3 --act --gui` — **아직 한 번도 안 돌림**. 실물 스택이 노트북에서 돌고 있어(GPU 4.9 GB) 사용자가 "실물 끝나면 알려줌".
- 발제 확인: 시뮬 영상은 필수 아님 (연습용, 시뮬 성공을 실물 합산 금지, 도전 C 만 시뮬 시드 언급).

[[sim-session-setup-1210]] [[worktree-layout]] [[state-1212-handoff-drop-ik]]

**20:40 추가 — 관측 지점 4곳 (viewpoints) 적용**: solo mission_node 에 `viewpoints` 파라미터 (기본 실물 A(-0.60,0.69) B(-0.65,-0.11) C(-1.70,0.49) D(-1.65,-0.21)), 못 찾으면 가까운 안 간 지점부터 → 도착 뒤 0.25 m 후진 → 스캔, 다 보면 부재 보류. 재스캔 자리(center_x/y) 한 곳 방식 대체. james 메인 폴더 solo/ 에 **미커밋**, ~/dockerWorkspace/recycle_solo_ws 에 복사·빌드 끝 (lv3.sh solo_setup 하면 브랜치 내용으로 덮어써짐 주의). 시뮬: solo 노드가 실물 지도 쓰던 문제 → solo_sim_params map_yaml __SIM_MAP__. 시뮬 1 회차(seed 1): 지점 D·B·A 방문 확인, 종이팩은 첫 스캔에서 찾았으나 시뮬 ACT 집기 실패 뒤 사라짐 → 성공 0. 실물 미확인.
**21:00 정정**: 메인 폴더가 그새 fix/opencr-comm-tolerance (3b528a5, develop+#142) 로 바뀌어 있었고 feat/solo-drop-ik 에 ddc869a(presearch 한 번·Lens-0 ACT) 가 있었는데, 처음 복사가 옛 11b71db 기준이라 ddc869a 를 되돌렸음 → git merge-file 로 합쳐(충돌 0) 메인 폴더·노트북 solo ws·시뮬 사본 다시 빌드. Pi(10.2.170.57) 는 3b528a5 깨끗, 19:36 빌드가 최신 (이번 수정은 Pi 무관). 교훈: 다른 폴더에 파일 덮어쓸 땐 cp 말고 대상 HEAD 기준 3-way.
**21:00 누운 물체 맞춤 수정 (사용자 지시 "집는 거만 반영", 관측 지점은 사용자가 나중에 한 번에 바꿈 — 그때까지 viewpoints 건드리지 말 것)**: align_node 에 turn_backoff_distance 0.34·turn_backoff_min_turn_deg 15 (누운 물체 가까운데 크게 돌면 먼저 물러남), max_axis_jump_deg 30 (odom 기준 긴 축이 바퀴 사이 크게 바뀌면 멈춤). 원인 = 12-12 20:44 실물 회차 페트병 6 바퀴 헛돎·침. 메인 폴더 미커밋, 노트북 solo ws·시뮬 빌드 끝. 시뮬 seed1 에선 1 바퀴에 맞춰져 새 분기 안 탐 (회귀 없음만 확인), 실물 미확인. A 지점 = 도면 출발 구역 (반대편 로봇 자리) — 사용자 앎.
