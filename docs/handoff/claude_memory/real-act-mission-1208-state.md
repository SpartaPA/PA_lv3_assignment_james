---
name: real-act-mission-1208-state
description: 12-08 밤 실물 ACT 미션 진행 상태 — 브랜치·고친 것·남은 실물 확인 (다음 세션 시작점)
metadata:
  node_type: memory
  type: project
  originSessionId: e60a53a8-1a11-4908-a85b-52a112947720
  modified: 2026-12-08T13:54:33.475Z
---

브랜치 (push 됨, PR 안 올림 — 사용자가 실물 확인 뒤 결정):
- feat/act-mission-real-v6 (e72a219): real_v6 ACT 설정(pa3 = pa22 같은 로봇, joint_offset=PA22_ZERO), pi_all manual_grasp,
  arm_task Gate busy 대기·응답 15 s, AMCL 초기자세 재전송, nav2 bond 10 s, arm_look_timeout_margin_s, bin_locate.viewpoint
  (지도 가운데 −1.10,0.27) 회차당 1번 + 그 뒤 수거함 없으면 회차 종료, mission_real_pa3.yaml 덧씌움
- fix/safety-gate-heartbeat-thread (73e9705): heartbeat·joint_states 별도 콜백 그룹
- Pi 는 두 브랜치를 로컬 merge 해서 빌드 (Pi 빌드는 -j1 필요할 수 있음 — 메모리 3.7 GB, 스왑 0 으로 멈춘 적 있음)

12-08 확인된 사실: 실제 시작 자리는 지도 (−0.6, 0.99, 0°) (auto_localize 92~98% 일치, (0,0) 아님). 경기장 대칭 → 후보 2곳.
Pi 에서 Nav2 까지 돌리면 라이다 1 s 지연 → collision_monitor 정지 → 사용자 결정으로 Nav2 를 노트북 컨테이너로 옮김
(~/lv3.sh nav 창, pi_all navigation:=false). 이 구성은 아직 실물 미확인 (Pi 꺼짐).
물품 후보 로그 좌표는 odom 기준이라 지도 밖처럼 보여도 정상 (map 확정 좌표는 경기장 안).
시작 자리에서 수거함 태그 0 개 — 관측 지점에서 보이는지 미확인. 종이팩을 캔으로 겹쳐 보는 일 있음.

**Why:** 마감 12/13, 실물 ACT 집기·넣기 단계는 아직 한 번도 못 감.
**How to apply:** 다음 세션은 `bash ~/lv3.sh` 실물 시험 → ~/lv3_logs (console·runs·frames) 분석부터. [[real-mission-runner-logs]]
