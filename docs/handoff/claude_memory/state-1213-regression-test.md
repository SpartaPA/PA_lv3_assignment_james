---
name: state-1213-regression-test
description: 12-13 새벽 상태 — PR #154(fix/act-lying-mask-fallback, #153 합침) 최신 8f42984, 대상 고르기 회귀 시험 target_logic_test (11 회차, 73 검사 0 실패), 남은 미검증 (다음 세션 시작점)
metadata:
  type: project
---
- 메인 폴더·노트북 컨테이너 = fix/act-lying-mask-fallback @ 8f42984 (Draft PR #154 → feat/my-integration, #153 merge 포함). Pi = feat/my-integration 427d630 (Pi 변경 없음).
- 회귀 시험: `ros2 run recycle_solo target_logic_test $(ros2 pkg prefix recycle_solo)/share/recycle_solo/test/fixtures/*.yaml` (컨테이너). 고칠 때마다 이걸 돌리고 넘길 것. `--legacy` 는 예전 버그 재현용.
  fixtures 만드는 스크립트: ~/dockerWorkspace/.mkfix.py (녹화 ~/dockerWorkspace/lv3_bags + runs/vlm_watch.json + console 로그).
- 녹화: solo_nav 가 늘 노트북 컨테이너에서 가벼운 토픽 녹화 → ~/dockerWorkspace/lv3_bags/<시각> (mcap, stop 전엔 storage_id mcap 로 직접 읽기).
- 12-13 결론: 실패 대부분 코드(접근·맞춤·대상 짝짓기), VLM(Lens) 인식은 맞았음. 누운 물체 맞춤 25 건 중 성공 2 (접근 방향이 긴 축과 무관 → 맞춤 큰 우회).
- 미검증 (실물·시뮬 필요): 긴 축 재접근 뒤 맞춤·집기, 투명 페트 solo 깊이 대체 파지, 홈 (-0.37, 0.93) 185° 복귀, 01:39 드라이버 joint_states 끊김 원인.
- 라이다 base_scan = base_link 기준 x -0.024, yaw 90° (pa3 URDF). 홈·출발 = 실제 놓는 자리 벽 맞춤 평균.
[[feedback-verify-before-handoff]] [[feedback-settings-in-repo-not-lv3]] [[feedback-never-merge]]
