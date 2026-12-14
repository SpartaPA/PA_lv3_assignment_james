# 12-14 07:55 제출 회차 텍스트 기록

- 지시 "전부 수거해줘" → 캔·종이팩·페트 3 개 넣음 → 시작 자리 복귀 (success, 약 13 분)
- 결과 정리: [docs/real_results_20261211_14.md](../../real_results_20261211_14.md)
- 실행 코드: `code_version.txt` (develop, PR #178·#179)
- rosbag(`20261214-075443`, mcap): [rosbag (네이버 MYBOX)](https://naver.me/xjY1Ulnr)
- 시연 영상(`20261214_075512.mp4`): [영상 (네이버 MYBOX)](https://naver.me/xcgvAXCq)
- 재생: `ros2 bag play 20261214-075443/ --storage mcap`

| 파일 | 내용 |
|---|---|
| `console/*_solo_cmd.log` | 미션 노드 (대상 선택·주행·집기·넣기 흐름) |
| `console/*_solo_nav.log` | Nav2·AMCL·Wi-Fi 중계 |
| `console/*_solo_pi.log` | Pi 로봇 구동 (ros2_control·Gate·카메라) |
| `console/*_act_server.log` | ACT·Lens-0 서버 |
| `mission_run/mission.jsonl` | 사이클별 결과·시간 |
| `mission_run/vlm_watch*.json` | Lens-0 탐지 기록 |
| `act/log.jsonl` | ACT 집기 단계별 기록 (posture·measure·result) |

콘솔 로그는 터미널 색 코드만 지웠고 내용은 원본 그대로다.
