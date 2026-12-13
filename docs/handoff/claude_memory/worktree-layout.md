---
name: worktree-layout
description: 실물=메인 작업트리, 시뮬=별도 worktree ~/git/RealPJ3/lv3_sim (12-10 구성), 세션도 분리
metadata:
  type: project
---
2026-12-10 사용자 지시로 구성.
- 메인(실물 코드) = `~/git/RealPJ3/PA_lv3_assignment_james` — 실물·미션 코드 세션은 여기서만
- 시뮬 = worktree `~/git/RealPJ3/lv3_sim` (처음 브랜치 sim/pa3-bin-tags) — 시뮬 실험 세션은 여기서
**Why:** 같은 폴더에서 두 세션이 브랜치를 바꾸면 서로의 파일이 통째로 바뀜.
**How to apply:** 메인 폴더에서 sim 브랜치로 checkout 하지 않음. 시뮬 작업은 lv3_sim 에서. 시뮬 세션의 Claude 메모리 폴더는 경로가 달라 따로 생길 수 있음 → 공통 기억은 이 폴더를 읽을 것.
[[state-1210-one-cycle-d435]]
