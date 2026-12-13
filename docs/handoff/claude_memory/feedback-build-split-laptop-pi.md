---
name: feedback-build-split-laptop-pi
description: 빌드가 필요한 변경은 노트북·Pi 를 나눠 무엇을 빌드할지(또는 필요 없음) 꼭 알려 줄 것 — 12-11 사용자 지시
metadata:
  type: feedback
---
2026-12-11 사용자: "앞으로 build가 필요한 케이스면 꼭 노트북/Pi 나눠서 알려줘"
**Why:** solo 구조에서 코드가 Pi(팀 bringup)·노트북 호스트(ACT 서버)·노트북 컨테이너(solo 미션·Nav2) 에 나뉘어 돌아, 어디를 다시 빌드해야 하는지 헷갈림.
**How to apply:** 변경을 보고할 때마다 "노트북: … / Pi: … (필요 없음이면 필요 없음)" 를 명령과 함께 따로 적는다. solo 는 노트북 `bash ~/lv3.sh solo_setup`, Pi 는 `colcon build --packages-select recycle_bringup` 등. [[state-1211-solo-run]]

12-11 밤 재지적: 답 끝에 항상 고정 형식으로 따로 적을 것 — "빌드: 노트북 = (했음/필요/없음 + 명령) · Pi = (필요/없음 + 명령)". 내가 이미 빌드했으면 "사용자가 할 빌드 없음" 을 분명히.
