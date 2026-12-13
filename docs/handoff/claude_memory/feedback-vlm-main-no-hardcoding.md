---
name: feedback-vlm-main-no-hardcoding
description: 메인은 VLM — 로봇은 VLM(자연어)으로 받은 지시만 수행, 스크립트가 지시를 대신 보내거나 순서대로 진행하지 말 것. 하드코딩 지양(값은 yaml 파라미터)
metadata:
  type: feedback
---

- 메인이 VLM 이다. 미션은 사람이 말로 한 지시를 VLM 이 해석한 작업만 수행한다. 시험 스크립트가 `/mission/collect` 를 직접 보내거나 "종이팩 → 캔 → 페트" 처럼 순서대로 지시하는 로직을 만들지 않는다 (2026-12-01 drop_test.sh 에서 지시 송신 제거, 사용자 지적).
- 하드코딩 지양: 동작 기준값은 yaml 파라미터로 (mission.yaml, drive_speed.yaml 등). 코드에 숫자를 넣어야 하면 파라미터로 빼고 기본값만 둔다.
- 다만 제어 루프 값(이동 허용 오차 등)을 VLM 명령으로 실행 중 바꾸게 하는 것은 권하지 않았고, 사용자는 "로직 수정 + yaml 파라미터" 를 택함.

**Why:** 사용자: "이번에는 각본대로 하는게 하나 없으니까, 되도록 하드코딩은 지양해. 메인이 VLM이야." 각본(정해진 순서)대로 도는 코드가 실제 상황과 어긋나 실패가 반복됨.

**How to apply:** 새 기능·시험 도구를 만들 때 지시는 console.sh 명령 창(VLM)에서만 들어오게 하고, 새 임계값은 yaml 에 노출한다. [[feedback-no-moving-repos]]
