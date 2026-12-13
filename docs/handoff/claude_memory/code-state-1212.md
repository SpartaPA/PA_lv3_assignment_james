---
name: code-state-1212
description: "12-12 오후 코드 상태 요약 — feat/my-integration dba9014 (push 됨, origin 과 같음), 브랜치 커밋 흐름·인계 문서·미커밋 파일 (다음 세션 시작점)"
metadata:
  node_type: memory
  type: project
  originSessionId: 462fdf27-83ad-428a-8d0e-a3bc4771c5b2
  modified: 2026-12-12T06:30:47.693Z
---

2026-12-12 기준 메인 폴더 = `feat/my-integration` @ `dba9014`, origin 과 동기 (push 완료). develop 위에 Draft #127~#132·#134 merge(6fb999c) + 아래 커밋.

커밋 흐름 (오래된 → 최신):
- `bce36a0` right_wheel_reversed (recycle_hardware OpenCR 오른쪽 명령·엔코더 부호 반전, 기본 false, pa3 만 robot.env 로 켬)
- `5d3b84c`·`95a2e7d` ik_finish tip_advance (수평만, pa3 real_v6 설정 0.03)
- `cc79ec1`·`8ec83a8` 그리퍼 grip_speed·grip_settle, Gate gripper.max_velocity 0.03→0.06 (Pi 빌드 필요: recycle_safety_gate recycle_description)
- `0ee9cde` open_span 0.032, ACT max_cycles 4
- `e55dc6d` 인계 문서 docs/handoff_20261212_pa3.md, tools/real/lv3.sh(사본), tools/act_pick_pa22 수집 환경(robots/pa3.env, pickloop, train/ 스크립트)
- `dba9014` 학습 = pa3 수집 + pa22 89 개 합치기 → real_v6_050000 에서 이어 20K, 수집 = 캔·페트·종이팩 × 서기·눕기 각 10+

solo 미션 코드는 별도 브랜치 `feat/solo-vlm-instruction` (최신 d1eefb7 계열), lv3.sh solo_setup 이 가져와 컨테이너 빌드. 인계자는 feat/my-integration 만 checkout.

실물 결과: 12-12 14:51 첫 집기 성공(캔) 하지만 수거함에 덜 다가감 → drop_near_reach 0.33. ACT 는 주기 내내 정체 → IK 가 실제 접근 = VLA 점수 위험 → pa3 데이터 수집·미세조정이 남은 핵심.

미커밋 (남의 것/용도 미확정, 건드리지 말 것): todo.md, tools/real/relocalize.py, tools/real/bringup_tmux.sh, ros2/platform/third_party/angles_repo/, sim/assets/pano/.
세부 회차 기록은 [[state-1211-solo-run]], 영점은 [[feedback-no-remeasure]].

**12-12 16:15 갱신:** `6cf1a91` push (feat/my-integration) — pa3 무인 ACT 수집: pa3.env(IP mDNS·그리퍼 SIGN +1/CLOSED -0.011·PICK_URDF_LIMITS), joint_zero.narrow(로봇 URDF 한계), return_path clamp, PICK_AUTO 반복(place·대상 없음 3 연속 멈춤), 빈손이면 그 자리에서 열기, 학습 밝기·대비 0.6~1.4.
수집 명령: `PICK_AUTO=1 PICK_ROBOT=pa3 PICK_SCRIPT=tools/act_pick_pa22/pick_robot.sh bash tools/act_pick_pa22/pickloop.sh --file <(for i in $(seq 7); do echo 캔을 집어; echo 페트병을 집어; echo 종이팩을 집어; done) -- --stream-resume 10` (Pi 는 `ACT_STREAM=1 bash ~/lv3.sh solo_pi` 하나만, lv3 미션과 동시 금지).
16:05 기준 DONE(placed) 2 개(캔·페트). 남은 문제: 세운 캔 빈손 잦음(원인 미확정), 비스듬한 종이팩 모서리 집기, 관절3 처짐으로 stream_timeout. 목표 60+ 모이면 train_real_v6.sh.
**12-12 16:25:** `9670730` 내려놓기 자리 피하기(--place-avoid-file, 다른 종류 마지막 자리 0.10 m 밖, pickloop AUTO 가 ~/act_pick_data/place_positions.json 사용·시작 때 지움). Draft PR SpartaPA/PA_lv3_assignment_james#141 (feat/my-integration → develop, Draft #127~#134 merge 포함). 사용자가 직접 commit·push·PR 요청해서 내가 함.
**12-12 17:05:** `fd2c40a`(IK 넘김 관절 처짐 무시·빈손 뒤 닫기·자리 기억 유지·일시 HOLD 건너뛰기) + 다른 팀원 `d08763a`(pa05 lv3) merge `0cd22bb` push, PR #141 본문 갱신.
미커밋: train_real_v6.sh 에 prepare `--pattern "${EP_GLOB:-20261212*}"` (기본 20261208* 라 pa3 0 개로 걸러짐) — 커밋은 권한 거부로 사용자에게 넘김.
데이터: DONE(placed) 12 (can 7·pet 4·carton 1, 전부 세움) → prepare 12 통과, LeRobot 변환 features 가 pa22 와 동일 확인. 누운 물체 성공 0 (손가락 가림·손목 미회전·굴러감 추정, 미확정).
