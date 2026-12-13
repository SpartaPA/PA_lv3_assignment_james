---
name: state-1210-one-cycle-d435
description: "12-10 상태 — develop 기준 전환, one-cycle 브랜치·PR #121(D435 리셋), lv3.sh 팀 ACT 설정, 실물 실패 원인 (다음 세션 시작점)"
metadata:
  node_type: memory
  type: project
  originSessionId: fca819b3-c3e1-42ba-9268-b2c464abfffb
  modified: 2026-12-10T01:57:54.189Z
---

2026-12-10 기준. 사용자 결정: **develop 기준으로 진행** (옛 feat/pa3-pi-load·act-mission-real-v6 는 쓰지 않음, 로봇은 모두 같으니 pa3 전용 설정 불필요).

**브랜치 feat/pa3-one-cycle-per-command (b64a88b, push, PR 없음)** = develop + 1 커밋
- `one_cycle_per_command`: 종류 지정 지시는 PLACE 성공 → COMPLETE(success) → 다음 지시 대기. all 은 끝까지
- `keep_memory_across_commands`: 새 회차도 스캔 기억·viewpoint_done·collected 유지 (presearch 다시 안 함)
- 둘 다 기본 false, 켜는 곳 `config/mission_one_cycle.yaml` (lv3.sh 가 파일 있으면 overlay)
- 단위 테스트 55 통과. 연속 지시 재탐색 생략은 실물 미검증. Pi 는 아직 develop(fd53b64) — 이 브랜치 시험 안 됨

**PR SpartaPA/PA_lv3_assignment_james#121 (fix/d435-initial-reset, 37b7898)**: robot/pi_all launch `camera_initial_reset` (기본 false). 팀 공용. merge 안 함, 실물 복구 미확인. 노트북 작업트리에 같은 수정이 미커밋으로 남아 있음

**~/lv3.sh 변경 (백업 ~/lv3.sh.bak_1209)**: ACT_CFG 기본 = 팀 `act_pick_papimon_real_v6.yaml`, `-p ckpt:=~/act_models/real_v6_050000/pretrained_model` 로 모델 경로만 바꿈 (노트북에서 서버 "준비" 확인). pa3 cfg 와 관절 영점 합은 같음(−2.356)

**12-10 실물 실패 원인**
- 10:11 회차: Pi load 10.9 → heartbeat 3 ms 끊김 → Gate 가 팔 둘러보기 취소 → 복구 HOME 이 joint2 0.746>0.6 로 Gate 거부 → 실패 (출발 전)
- 라이다 재장착 뒤 /dev/ttyUSB0 미인식 → AMCL 실패 (다시 꽂아 해결)
- D435 영상 0 장 (camera_info 발행자 0) → VLM 창 180 s 대기 → #121 로 대응
- Pi `~/lv3_runs/bins.yaml` 없음 (수거함 yaml 대체 없음)
- 미해결: Pi 과부하 (팀원은 무엇을 끄고 도는지 확인 필요), HOME 속도 거부

**운영**: 노트북 재부팅 뒤 `docker start isaacRosDocker` 필요 (VLM 창이 바로 꺼짐). Pi 빌드에서 새 파일 No such file → `rm -rf build/<pkg> install/<pkg>` 후 재빌드. 컨테이너 lcy_ws 소스는 복사본(git 없음) → docker cp 후 colcon.

**세션 분리 (12-10 사용자 지시)**: 이 세션 = 코드·실물 중심 (실물 실행·로그 분석·미션 코드). 시뮬레이션 실험 기능 브랜치는 별도 세션에서 작업 → 여기서는 sim 작업을 하지 않음.

[[real-mission-runner-logs]] [[feedback-verify-before-handoff]] [[sim-real-look-1209-state]]
