---
name: recycle-robot-ops-lessons
description: 작성자 PC 에서 시뮬레이션을 돌릴 때 실제로 겪은 함정 — 프로세스 끄기, 실행 중 스크립트 수정, GPU, 위치 추정 가정
metadata:
  type: feedback
---

- setsid 로 띄운 run.sh 는 `ps -eo pid,args | awk '$2=="bash" && $3=="sim/run.sh"'` 로 PID 를 찾아 TERM. `pgrep -f`/`pkill -f` 는 자기 셸 명령줄에 걸려 셸이 죽는다(exit 144). 컨테이너 안은 `docker exec <c> pkill ...` 로 직접(bash -c 를 거치면 그 bash 가 걸림).
- `setsid run.sh &` 의 `$!` 는 바깥 PID 라 안쪽 run.sh 가 남을 수 있다 → 끈 뒤 반드시 남은 프로세스 확인. 이를 놓쳐 이전 Gate 에 대고 시험한 적이 있음.
- 실행 중인 bash 스크립트(run.sh·console.sh)는 제자리 수정하지 말고 새 파일로 써서 mv (새 inode).
- run.sh 는 flock 으로 한 번에 하나. 사용자가 GUI 로 띄워 둔 시뮬레이션이 있으면 끄기 전에 묻는다.
- AMCL 은 시작 구역(0.55, 0.55)에서 출발한다고 가정 → 다른 곳에 생성하면 Nav2 가 모든 목표에서 code 6.
- "같은 파일이라 하나 지운다" 전에 `ls -la` 로 심볼릭 링크인지 본다. cmp 는 링크를 따라가 같은 파일끼리 비교한다 (2026-12-01 링크 원본을 지웠다가 expand_urdf.sh 로 재생성).
- docker/container_build.sh 는 저장소를 통째로 다시 복사하므로 시뮬레이션이 도는 중에는 빌드하지 않는다.

**Why:** 2026-11-30~12-01 에 실제로 사용자 시뮬레이션을 죽이거나, 잘못된 대상에 시험하거나, 결과를 틀리게 보고할 뻔한 일들.
**How to apply:** sim 실행·종료·빌드 전에 확인. 관련: [[recycling-robot-env]], [[recycle-robot-project3]]

- 12-09: 내 컨테이너 시험(scratchpad/ready_test.sh)의 가짜 /scan 노드(`python3 -`, fake_scan99) 8개가 도메인 99 에 3시간 남아 sim/run.sh 의 AMCL 을 막음("AMCL 위치 없음" 반복). 시험 끝나면 `docker exec isaacRosDocker ps -eo pid,etime,args | grep "python3 -$"` 로 남은 것 확인·PID 로 끄기. 시험 도메인은 99(sim) 피할 것.
