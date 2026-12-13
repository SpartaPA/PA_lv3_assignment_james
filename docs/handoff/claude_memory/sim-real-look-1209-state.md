---
name: sim-real-look-1209-state
description: "12-09 밤 상태 — sim/pa3-bin-tags 푸시(29f9442), 실물 모습 시뮬 미검증 항목, pa3 실물 문제 원인, 다음 세션 시작점"
metadata:
  node_type: memory
  type: project
  originSessionId: e60a53a8-1a11-4908-a85b-52a112947720
  modified: 2026-12-09T13:19:20.253Z
---

2026-12-09 22시 기준. 작업 트리는 develop (원격보다 31 뒤, pull 안 함).

**브랜치 sim/pa3-bin-tags (푸시됨, PR 없음, 29f9442)**
- `sim/run.sh --bin-tags`: 시뮬에서도 bin_tags + bin_source live. 시나리오 `start_known`, `viewpoint`, `tag_max_dist_m`
- `p3_pa3.json`: 실물 재현(태그 0 → 관측 지점) 시뮬에서 확인됨. 캔 수거함 위치 0.53 m 어긋남(미해결)
- 시뮬 실패: "전방 장애물 0.25 m", "통과 가능한 경로 없음" — 태그 기능 이전부터 있던 것으로 추정, 비교 안 함
- `real_look`(recycle_scene.py): 벽 반투명 청회색, 기둥=얇은 판+원형 클램프, 안쪽 끝(1.575,0.455)(0.825,1.545)=알루미늄 프로파일, 카펫 텍스처(tools/panorama/make_carpet.py), 흰 수거함, 그리퍼 검정, color_fx 607.1
- **미검증**: 기둥 모양·프로파일·카펫·반투명·그리퍼·화각은 시뮬 화면으로 실물과 비교 못 함 (벽·바닥 색만 비교 완료). 기둥 치수는 사진 환산 추정
- 실물 비교 방법: 시뮬 p3_pano_check 띄우고 overview_scan capture 13 장(--angles=, relay 로 raw→jpeg) → stitch → 실물 `~/lv3_logs/pano/20261209-201732/` 와 비교

**pa3 실물 미션 (feat/pa3-pi-load)**
- 관측 지점 방향 수정 8490259 는 Pi 에 안 들어감 (Pi 는 feat/act-mission-real-v6, merge 필요: `git merge origin/feat/pa3-pi-load`)
- 제자리 회전·후진 = Nav2 복구 동작 (출발 자리가 비용 구역, MPPI vx_min -0.2)
- 사용자가 관측 지점 둘러보기 끝나기 전에 끔 → 태그 인식 여부 미확인

**운영 교훈**: Bash 의 `( … &)` 백그라운드는 호출 끝나면 죽음 → run_in_background 사용. 컨테이너 lcy_ws 가 sim 작업공간(sim.local.env). 내가 남긴 대기 루프·프로세스는 끝날 때 확인해 끌 것. [[real-act-mission-1208-state]] [[feedback-verify-before-handoff]]
