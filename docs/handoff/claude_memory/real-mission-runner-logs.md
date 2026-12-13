---
name: real-mission-runner-logs
description: "실물 미션은 ~/lv3.sh 로 실행, 로그는 ~/lv3_logs 에 모아 매 회차 분석 (사용자 요청 12-08)"
metadata:
  node_type: memory
  type: feedback
  originSessionId: e60a53a8-1a11-4908-a85b-52a112947720
  modified: 2026-12-08T10:13:04.251Z
---

실물 미션 실행기 `~/lv3.sh` (노트북, 저장소 밖): 인자 없음=Pi pi_all(ssh)+VLM 명령 창(isaacRosDocker, LANG=C.UTF-8), pi/cmd/check/stop/logs/clean. DOMAIN 기본 11, Pi=pa3@pa3rpi.local, Pi install=~/git/PA_lv3_assignment_james/install, 컨테이너 ws=/root/lcy_ws.
로그: `bash ~/lv3.sh logs` → ~/lv3_logs/{runs (Pi ~/lv3_runs 회차 jsonl), pi_ros (Pi ~/.ros/log/latest), laptop (컨테이너 /root/lv3_runs)}. stop 이 자동으로 먼저 모음. 창마다 화면 출력 전부 ~/lv3_logs/console/<시각>_<pi|act|cmd>.log (script 로 기록, 12-08 추가).

**Why:** 사용자가 "미션 수행하면 log 폴더를 따로 만들어 계속 쌓아서 분석해줘" (2026-12-08). 긴 명령 붙여넣기는 둥근 따옴표로 깨져 스크립트로 요청.
사용자에게 로그 줄을 보내 달라고 하지 말 것 — 필요한 출력은 파일로 남게 만들고 직접 읽는다 (12-08 지적).
**How to apply:** 미션 결과를 물으면 먼저 `bash ~/lv3.sh logs` 후 ~/lv3_logs/runs/<run_id>/mission.jsonl 과 pi_ros 로그를 분석. 노트북 터미널(pa3-Legion)과 Pi(pa3rpi) 프롬프트를 구분해 안내. [[recycle-robot-ops-lessons]]
