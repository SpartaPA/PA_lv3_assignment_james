---
name: recycle-robot-project3
description: 발제 경기장 기준 현재 상태(2026-12-01) — 되는 것·안 되는 것·원인, 문서 위치, 다음 할 일
metadata:
  type: project
---

**현재 상태 (2026-12-01, Isaac round_001, 모두 미커밋)**
- 말로 지시 → 주행(Nav2) → 인지(깊이·높이 분류) → VLM 확인 → 집기 → 운반 → 수거함 넣기 → 확인: **종이팩 성공** (사용자 GUI 실행 포함, 실제 위치로 확인)
- 캔 0/3: 쥐기·들기는 됨, 수거함으로 출발하는 제자리 회전 중 차체 출렁임과 함께 빠짐
- 페트병 0/2: 열린 손가락이 접근 중 병을 밀어 올림 + 뚜껑만 쥐어 흔들려 빠짐. 종이팩 실패 건도 같은 접근 문제
- VLA(upstream 체크포인트): Gate 경유 실행은 되지만 그리퍼를 닫지 않아 집기 0/2. 미션과 미연결
- 실물 로봇 미시험
- 원인·수치는 todo.md 13~15절, 진행 기록은 docs/project3_plan.md

**팀 공유 문서**: docs/overview2.html (artifact https://claude.ai/artifact/CaEhkqJDqwjuM1u2TZQA56, v17, 4장 = 최적화 TODO 1~3순위).
docs/overview.html 은 이전 판으로 보존 (https://claude.ai/artifact/Rdji1nEWrbjhzcQUmtY9o1). 팀원은 HTML 만 보고 판단하므로 바뀐 것은 반드시 반영.

**이번 세션에 들어간 주요 구조**: Safety Gate 연속 스트림 모드(safety_stream:=true / SAFETY_STREAM=1), 미션의 받침대 기억·VLM 불일치 정지,
sim/say.py 명령 검증(다시 묻기), drive_speed.yaml, 그리퍼 강성 400·마찰 1.2(시뮬레이션만), 운반 중 속도 절반, sim/vla.sh.

**다음 후보 (사용자 결정 대기)**: 캔 회전 낙하(운반 구간 10 Hz 기록부터), 열린 손가락 접근 문제, 페트 몸통 파지, 운반 중 빈손 감지.
코드 검증 팀이 낸 "실물 전 필수"(물리 E-stop, /cmd_vel 출처 중재, 후진 사각, heartbeat 끊김 때 팔 취소, 바퀴↔팔 인터록)는 todo.md 12절.

관련: [[recycling-robot-decisions]], [[recycle-robot-ops-lessons]], [[recycle-robot-user-prefs]]
