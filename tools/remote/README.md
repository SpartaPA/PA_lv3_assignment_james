# 원격 작업: 맥 ↔ 리눅스 PC (2026-12-04)

역할: **PC** = Isaac 시뮬·데이터 생성·로봇 제어 (NVIDIA 필요), **맥** = ACT 학습(MPS)·데이터 검수·원격 접속.
연결: 같은 Wi-Fi 에서는 SSH (PC `pa27-Legion-Pro-5-16IAX10.local`, 지금 10.2.150.221, DHCP).
다른 네트워크에서는 Tailscale (아래 "밖에서 접속").

## 처음 한 번

맥 터미널에서 (PC 에 맥 키가 이미 등록돼 있음):
```bash
ssh pa27@pa27-Legion-Pro-5-16IAX10.local 'cat ~/PA_lv3_assignment_james/tools/remote/mac_setup.sh' > /tmp/lv3_mac_setup.sh && bash /tmp/lv3_mac_setup.sh
```
- `~/.ssh/config` 에 `lv3-pc` 추가 (연결 재사용·끊김 방지)
- `~/lv3/train` 학습 환경 (uv, Python 3.12, lerobot 0.7.0 = PC 와 같은 버전, rerun, trackio), MPS 확인
- 명령 `~/lv3/bin/lv3-*` (PATH 에 추가), VS Code 가 있으면 Remote-SSH 확장 설치

PC 에서 (이미 해 둠): `tools/remote/pc_setup.sh` → `~/.tmux.conf`, 명령 `lv3` (tmux 작업 세션).

## 매일 쓰는 것

| 어디서 | 명령 | 하는 일 |
|---|---|---|
| 맥 | `lv3-shell` | PC 의 tmux 세션 `lv3` 에 붙기 (창: sim · robot · data · train · shell). 맥을 닫아도 PC 작업은 계속 |
| 맥 | VS Code → Remote-SSH → `lv3-pc` | PC 저장소를 맥에서 편집·터미널 |
| 맥 | `lv3-pull <데이터셋 이름>` | PC `~/act_pick_data/lerobot/<이름>` → 맥 `~/lv3/data/<이름>` |
| 맥 | `lv3-train <데이터셋> <출력이름> [lerobot-train 추가 인자]` | MPS 로 ACT 학습 (README §5 와 같은 설정), 학습 기록은 `TRACK=1` (trackio) |
| 맥 | `lv3-push <출력이름>` | 학습 결과 → PC `~/act_pick_data/models/<출력이름>` |
| 맥 | `lv3-viz <데이터셋> <에피소드 번호>` | rerun 으로 에피소드 영상·관절 보기 (학습 전 검수) |
| PC | `lv3` | tmux 세션 `lv3` 만들기/붙기 |

## 밖에서 접속 (Tailscale, 선택)

PC 에 tailscale 이 설치돼 있지만 로그아웃 상태. 쓰려면 한 번:
1. PC: `sudo tailscale up` → 나오는 주소를 브라우저에서 열어 로그인
2. 맥: Tailscale 앱 설치 후 같은 계정 로그인
3. 맥: `LV3_PC=<PC 의 tailscale 이름> lv3-shell` 또는 `~/.ssh/config` 의 `lv3-pc-ts` 사용
