# 인계: 다른 컴퓨터에서 Claude 작업 이어가기 (2026-12-13 19:40)

이 문서와 `claude_memory/` 만 있으면 새 컴퓨터의 Claude Code 가 지금까지의 맥락을 그대로 이어받을 수 있다.

## 1. 새 컴퓨터 준비 (한 번)

```bash
git clone https://github.com/SpartaPA/PA_lv3_assignment_james.git ~/git/RealPJ3/PA_lv3_assignment_james
cd ~/git/RealPJ3/PA_lv3_assignment_james && git checkout feat/my-integration
```

Claude 메모리 옮기기: Claude Code 는 `~/.claude/projects/<저장소 경로의 / 를 - 로>/memory/` 를 읽는다.

```bash
REPO=~/git/RealPJ3/PA_lv3_assignment_james
MEM=~/.claude/projects/$(echo "$REPO" | sed 's#/#-#g')/memory
mkdir -p "$MEM" && cp $REPO/docs/handoff/claude_memory/*.md "$MEM"/ && rm "$MEM/GLOBAL_CLAUDE.md"
# 사용자 전역 규칙 (한국어 답변·commit/push 규칙 등). 이미 있으면 내용을 합칠 것
[ -f ~/.claude/CLAUDE.md ] || cp $REPO/docs/handoff/claude_memory/GLOBAL_CLAUDE.md ~/.claude/CLAUDE.md
```

Claude Code 를 저장소 폴더에서 열고 첫 메시지를 이렇게 보낸다:
> `docs/handoff/HANDOFF_1213.md 와 메모리를 읽고 이어서 진행해. 이 컴퓨터의 경로·IP·설치는 실제로 확인해.`

주의: 메모리 속 경로·IP·계정(pa3, 10.2.170.x, ~/lv3.sh 등)은 **원래 노트북 기준**이다. 새 컴퓨터에서 실행 전에 확인한다 ([[feedback-env-may-differ]]).

## 2. 실행 (실물)

- 실행기: 팀 `tools/real/lv3.sh`. 원래 노트북(pa3)에서 쓰던 `~/lv3.sh` 는 내용이 다른 개인용이다 (pa3 연결·4 분할 창 등, 사본: `docs/handoff/lv3_pa3_personal.sh`). 새 컴퓨터에서는 팀 것을 쓰고, pa3 로봇이면 개인용 사본을 참고한다.
- solo 코드를 docker 작업공간으로 복사·빌드:
  `SOLO_BRANCH=origin/feat/my-integration bash tools/real/lv3.sh solo_setup`
  - `data/` 가 이미 있으면 덮어쓰지 않는다. 새 컴퓨터는 저장소의 `solo/data/bins.yaml` (실물 수거함 좌표)이 그대로 들어간다.
- 시작: `bash tools/real/lv3.sh` / 끄기: `bash tools/real/lv3.sh stop`.
- Pi 는 12-13 변경 없음 (빌드 불필요).
- ACT 서버(`tools/act_pick/act_pick_server.py`)는 Python 이라 다시 켜면 반영된다.

## 3. 지금 상태 (feat/my-integration, PR #154 머지)

| 항목 | 값·상태 |
|---|---|
| 위치 판단 | Lens 바닥 시선이 맞음 (줄자 42.4 vs 42 cm). 깊이는 5~10% 멀다 → Lens 대상을 깊이 덩어리로 안 옮김 (`vlm_snap_radius` 0) |
| 누운/세운 판단 (ACT) | solo 높이 최대 < 0.09 m 이면 누움, 없으면 상자 세로/가로 < 2.2. 누우면 깊이 안 쓰고 Lens 위치(앞 끝·먼 끝 가운데) |
| 수거함 (`solo/data/bins.yaml`) | 캔 (-2.15, 0.72) · 페트 (-2.15, 0.15) · 종이팩 (-2.15, -0.45) — 실물 넣기로 맞춤. 태그는 이름 맞바꾸기만 |
| 지도 | `arena_slam.pgm` 칸막이(x -1.50) 끝을 y 0.55 까지 연장 (추정, 실측 필요) |
| 명령 우선 | 처음 정한 대상이 우선. 맞춤·ACT 가 다른 종류를 보면 지금 대상을 끝낸 뒤 그 물체를 따로 집음 |
| 실패 뒤 | 0.25 m 물러나 다시 search, Lens 대상 위치 갱신 |
| 쥐고 갈 때 | 주행 중 손목 탐지 무시 + costmap 쓰레기 층 비움 (쥔 물체가 길을 막던 문제) |
| 넣기 | 들어가기 전 자리 0.30 → 0.50 m 도 봄, 지금 자리 넣기는 수거함 정면 25° 안만 |

## 4. 남은 문제 (우선순위)

1. 세운 캔이 손가락 사이로 빠짐 (같은 계산으로 성공·실패가 갈림). `act_runs/server_*/close_before_*.jpg`·`close_after_*.jpg` 로 원인 확인.
2. 누운 물체 집기 — 성공 기록 없음 (사용자: 지금은 세운 것만).
3. 스캔에서 Lens 가 종이팩을 페트로 분류.
4. search 중 보이면 바로 가기 — 미구현.
5. Pi ros2_control "stack smashing" (OpenCR 통신 오류 직후 드라이버 죽음) — 다시 켜야 함.
6. 칸막이 끝 실제 위치 확인 후 지도 조정.

## 5. 사용자 작업 규칙 (요약, 자세한 건 claude_memory/)

- 한국어. 머지는 사용자만 (요청할 때만). 새 브랜치는 feat/my-integration 에서, PR base 도 그곳, Draft.
- 설정값은 bash 인자가 아니라 코드·팀 설정 기본값에 (팀원 공유).
- 원인을 로그·사진·bag 으로 확인한 뒤 고친다. 고친 것은 시험(target_logic_test 73/0, tools/act_pick/tests)·빌드 후 넘긴다. 실물 확인 전에는 "검증됨" 이라 하지 않는다.
- 변경마다 노트북/Pi 빌드 필요 여부를 따로 적는다.
