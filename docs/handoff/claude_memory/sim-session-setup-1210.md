---
name: sim-session-setup-1210
description: "시뮬 세션 운영 — lv3_sim worktree·sim/pa3-bin-tags 계속 사용, 컨테이너 경로 분리, real_v6 ACT 시뮬 미지원"
metadata:
  node_type: memory
  type: project
  originSessionId: 3fd0fdef-5f2b-44bf-86e9-dfb075861f02
  modified: 2026-12-10T02:36:27.042Z
---

시뮬 세션은 ~/git/RealPJ3/lv3_sim (브랜치 sim/pa3-bin-tags 계속 사용, 새 브랜치 X — 시뮬은 사용자만 씀). 실제 코드 문제는 사용자가 코드 세션에 넘김.

- lv3_sim 에 git 제외 파일 복사함: sim/sim.local.env (CONTAINER_WS=/root/lcy_sim_ws 로 분리, SIM_ACT_SHARE=~/dockerWorkspace/act_share_sim), docker/ 폴더.
- isaacRosDocker 안 심볼릭 링크 /home/pa3/git/RealPJ3/lv3_sim -> /root/lcy_sim_ws/src/PA_lv3_assignment_james 필요 (컨테이너 재생성 시 다시).
- 실행: docker start isaac-lab-base → sim/run.sh --scenario p3_pa3 --bin-tags --no-vlm --gui
- 화면 확인: Isaac 뷰포트는 흰색 → /camera/color/image_raw 한 장 저장해 봄.
- 12-10 저녁: 시뮬은 실물 코드에 연결 (복사 없음). SIM_ACT_REPO(ACT·Lens 코드)·SIM_ACT_CFG(real_v6 모델 값+detect, model_overlay.py)·SIM_MISSION_CFG(lv3.sh 와 같은 미션 yaml 겹침, mission_overlay.py). 컨테이너 /root/lcy_sim_ws 는 develop 사본 + one-cycle 패치로 빌드 (scratchpad, 커밋 없음). 시뮬 브랜치 수정은 커밋 없이 쌓아 둠 (사용자 지시).
- p3_pa3: real_items(실물 에셋)·random_items(실행마다 무작위 배치, SIM_SEED 로 재현).

관련: [[worktree-layout]], [[state-1210-one-cycle-d435]]
- 12-10: `~/lv3.sh stop` 의 local_kill 이 같은 isaacRosDocker 의 navigation.launch·nav2_container 와 호스트 lens_server.py·act_server.py 를 pkill → 돌던 시뮬 Nav2·Lens 가 같이 죽음. 실물 stop 전후로 시뮬 상태 확인할 것.
- 실물 사진만 찍기: Pi 에서 /tmp/grab_real.py (compressed 컬러 + joint_states) 로 저장해 scp. 노트북 컨테이너 DDS 는 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 + STATIC_PEERS 필요하고 그래도 영상은 끊김.
