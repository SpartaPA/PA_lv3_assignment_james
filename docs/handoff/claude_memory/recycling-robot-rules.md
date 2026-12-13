---
name: recycling-robot-rules
description: "분리수거 로봇 작업 시 반드시 지킬 안전·작업 규칙 (드라이버 재사용, 관절 추측 금지, mock≠실물 등)"
metadata:
  node_type: memory
  type: feedback
  originSessionId: d50b9335-54dc-4c80-9df4-c1d6a7512650
  modified: 2026-11-30T01:51:11.710Z
---

- 기존 드라이버를 확인하지 않고 새 드라이버를 만들지 않는다.
- 관절 순서, 단위, 부호, 속도 제한을 추측하지 않는다 (URDF/드라이버 코드로 확인).
- AI 출력값을 안전 검사 없이 모터에 전달하지 않는다.
- mock 성공을 실물 성공으로 보고하지 않는다.
- 기존 사용자 작업물을 삭제·덮어쓰지 않는다. `git reset --hard`, 무차별 `rm -rf` 금지.
- 대규모 리팩터링보다 작고 검증 가능한 변경 우선.
- 변경 후 수정 파일과 테스트 결과를 요약한다.

**Why:** 실물 로봇(Dynamixel/ManipulatorX)에서 추측·미검증 명령은 하드웨어 손상과 안전 사고로 이어진다. 사용자가 인수인계 문서에서 명시한 규칙.
**How to apply:** 코드 수정 전 기존 패키지·드라이버를 먼저 조사하고, 보고 시 mock/실물 검증 여부를 구분해 명시한다. 전역 CLAUDE.md 규칙(commit/push 직접 안 함, 한국어 커밋/PR 문구 제공 등)도 함께 따른다.

관련: [[recycling-robot-goal]]
