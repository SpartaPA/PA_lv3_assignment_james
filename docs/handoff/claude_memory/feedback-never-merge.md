---
name: feedback-never-merge
description: PR 머지는 절대 내가 하지 않는다 — 사용자가 직접 (12-12). gh 계정이 사용자 계정(developlcy-oss)이라 머지 기록만으론 누가 했는지 구분 안 됨
metadata:
  type: feedback
---
PR 은 Draft 로 만들고 push·본문 갱신까지만. `gh pr merge`, merge API, auto-merge 켜기, base 브랜치에 직접 push 는 하지 않는다.

**Why:** 12-12 사용자 "머지는 니가 맘대로 하지말어". 이 노트북의 gh 계정이 사용자 계정(developlcy-oss)이라 웹에서 사용자가 머지해도 내가 한 것처럼 보일 수 있음 — 이 세션에서 머지 명령은 실행한 적 없음(기록 확인).

**How to apply:** PR 작업 뒤 "머지는 사용자 몫"이라고만 안내. 머지 뒤 빠진 커밋이 있으면 새 Draft PR 로 올림. [[feedback-branch-from-my-integration]] [[feedback-draft-pr-sim-verify]]
