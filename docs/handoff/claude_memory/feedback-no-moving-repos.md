---
name: feedback-no-moving-repos
description: 사용자 저장소·작업 폴더를 옮기거나(mv) 이름 바꾸는 명령을 안내하지 말 것 — 받은 자리 그대로 쓰는 방법만
metadata:
  type: feedback
---

사용자 git 저장소·작업 폴더를 `mv` 로 옮기거나 이름을 바꾸라는 명령을 안내하지 않는다. 문서의 경로 구조와 다르면 설정(경로 변수)을 맞추는 쪽으로 안내한다.

**Why:** 2026-12-01 Pi 에서 `mv ~/git/PA_lv3_assignment_james ~/lv3_ws/` 를 안내했는데, 사용자는 ~/lv3_ws 를 "따로 만든 폴더" 로 알고 `rm -r` 해서 유일한 원본 저장소가 지워졌다. 사용자가 매우 화냄. 이 저장소는 .gitignore 가 /build /install /log /src 를 제외해 저장소 폴더 자체를 colcon 워크스페이스로 쓸 수 있어 옮길 필요도 없었다.

**How to apply:** 경로가 다르면 `--base-paths` 나 sim.env 의 LV3_WS 같은 설정으로 맞춘다. 파일을 옮기거나 지우는 명령을 줄 수밖에 없으면, 그 결과로 원본이 어디에 있게 되는지 명시하고 삭제 전에 확인하라고 적는다. [[recycle-robot-user-prefs]]
