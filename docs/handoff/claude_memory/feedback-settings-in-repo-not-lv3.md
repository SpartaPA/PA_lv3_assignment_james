---
name: feedback-settings-in-repo-not-lv3
description: 동작 값은 저장소 코드·팀 설정 기본값에 넣는다 — ~/lv3.sh(pa3 개인 실행기) 인자로만 넣으면 팀원에게 반영 안 됨 (12-12 지적)
metadata:
  type: feedback
---
**bash 파라미터(환경변수 옵션)로 만들지 말 것.** 미션·스캔·ACT 동작 값(속도, 관측 지점, 허용 각도, 탐지 거리 등)은 solo 코드 기본값이나 tools/act_pick/cfg 팀 설정에 넣는다. ~/lv3.sh 에는 로봇별 값(도메인·Pi 주소·ACT 설정 파일 선택 등)만.

**Why:** 12-12 사용자 "코드 수정하면 다른 사람들도 똑같이 되야지". 내가 arm_speed·viewpoints·min_range·align 허용을 ~/lv3.sh 인자로만 넣어 팀원 실행(tools/real/lv3.sh)엔 빠짐 → 806ffbf 로 기본값 이전.

12-12 두 번째 지적: "앞으로 설정값은 bash 파라미터화 하지말고 팀원들도 공유되게 코드 내에서 고쳐 제발" — 켜고 끄는 기능(녹화 등)도 옵션 없이 저장소 코드에서 기본 동작으로.

**How to apply:** 값 바꿀 때 먼저 "팀 공통인가?" 판단 → 공통이면 코드/설정 기본값 + PR. ~/lv3.sh 수정은 pa3 전용일 때만. [[feedback-vlm-main-no-hardcoding]] [[feedback-branch-from-my-integration]]
