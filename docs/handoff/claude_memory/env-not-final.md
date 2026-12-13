---
name: env-not-final
description: URDF·미로(경기장) 환경이 아직 확정 아님 — 물체 아래 받침대(상자)가 없어질 수 있음 (2026-12-02)
metadata:
  node_type: memory
  type: project
  originSessionId: 0a1fb4d4-76b6-4543-9d9e-34258de66f95
  modified: 2026-12-02T01:56:58.741Z
---

2026-12-02 사용자: URDF 와 미로 환경이 아직 확정되지 않았다. 지금 미로 파일은 집을 물체 아래에 항상 상자(받침대)가 있지만, 앞으로 없어질 수 있다.

**Why:** 받침대(stations) 전제 코드·URDF 기반 IK·벽 근처 처리 등은 환경이 바뀌면 다시 짜야 할 수 있어 지금 손대면 시간 낭비.
**How to apply:** 작업을 고를 때 환경·URDF 와 무관한 것(Safety Gate, 스크립트 정리, VLM 판정 로직, 결정·측정 항목)을 우선한다. 받침대·지도·팔 도달 범위에 묶인 작업은 확정 뒤로 미루자고 먼저 말한다. 2026-12-02 발제 공개: 물품은 바닥(세움·눕힘), 손목 D435, 맵은 1일차 추첨 → [[project3-brief]]. 관련: [[recycle-robot-project3]], [[recycling-robot-decisions]]
