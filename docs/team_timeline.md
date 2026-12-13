# 팀 타임라인 (날짜·시간별, 2026-11-27 ~ 12-13)

출처: 팀 노션(회의록·개인 일지·프로젝트 타임라인), GitHub PR (시각은 병합 시각, 한국시간; 작업한 시각이 아니라 병합된 시각이라 한꺼번에 병합한 PR 은 시각이 같다. 열린 PR 은 생성 시각), 저장소 문서.
**기록으로 확인되지 않는 부분은 "추정" 으로 표시**했다 (팀이 공동으로 한 작업 기준으로 채운 문장이며, 정확한 시각·발언은 기록이 없다).

이름 ↔ GitHub: 권형중=JuneKunst, 이창엽=developlcy-oss, 한지훈=polarnight1212, 김상화=SangHwaKim09.

## 11-27 (금)

- 회의: 진행 (노션 회의록 체크)
- 팀 진척 (노션): 팀명, 미션 논의, 사전 학습
- **권형중** (개인 일지): 각자 소개 및 프로젝트 파악
- **이창엽** (개인 일지): 미션 내용 발제 (제출 완료)
- **한지훈** (개인 일지): 미션 내용 협의
- **김상화** (개인 일지): 미션 출제 협의 (발제문 핵심 추리기)

## 11-30 (월)

- 회의: 진행 (노션 회의록 체크)
- 팀 진척 (노션): 코드 개발, VLM/VLA 모델 선정
- **이창엽** (개인 일지): 전체 소스 작업, 운용 모델 결정 (소스 80 %)
- **한지훈** (개인 일지): 모델 선정 및 비교 실험 (GPU 대 CPU 성능 약 9배)
- **김상화** (개인 일지): 프로그램 구조 설계 협의 (Isaac Sim + VLM 동시 구동 시 VRAM 8 GB 초과 → 가벼운 모델·CPU/GPU 분담, URDF·USD 시뮬 환경)
- 개인 일지 기록 없음: 권형중 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-01 (화)

- 회의: 진행 (노션 회의록 체크)
- 팀 진척 (노션): 발제 내용 재논의, 하드웨어 사양 재검토
- **이창엽** (개인 일지): 이번 미션 관련 소스 작업 (초안 소스 완료)
- **한지훈** (개인 일지): Lens-0 NF4 양자화 (원본 9 GB → VRAM 약 4 GB)
- **김상화** (개인 일지): 자동 SLAM 준비 (LiDAR 90° 돌아간 조립 → URDF 배치 보정) → [#18](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/18)
- GitHub (병합 시각):
  - 17:06 [#1](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/1) 분리수거 로봇: ROS 2 패키지·Isaac 시뮬레이션·팀 공유 문서 — 이창엽
  - 19:44 [#2](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/2) add local mcp setting to git ignore — 권형중
  - 20:55 [#3](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/3) 떨어뜨림 감지·바닥 다시 집기, 안전·미션 버그 수정, 이동 진동 수정, 빌드 문제 해결 — 이창엽
- 개인 일지 기록 없음: 권형중 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-02 (수)

- 회의: 진행 (노션 회의록 체크)
- 팀 진척 (노션): 미션 구현 필요 내용 구체화
- **권형중** (개인 일지): 외부 레포 의존성 제거 (드라이버·파일 자체 보유) / 회전 제어 보정 (실측으로 중심점·yaw 보정) / 프로젝트 이해 (ROS 2 코드 흐름 검토)
- **이창엽** (개인 일지): 조립 후 실측 진행, git 업데이트
- **한지훈** (개인 일지): Lens-0 토큰 계산·병목 해결 (추론 속도 약 10 % 상승)
- **김상화** (개인 일지): 자동 SLAM (노드 간 통신 지연으로 노드가 죽는 문제)
- GitHub (병합 시각):
  - 15:15 [#4](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/4) 명령 해석 모델 분리, 실측 검증 도구, Gate 노드 테스트, console 정리 감시자 — 이창엽
  - 15:16 [#5](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/5) 프로젝트 3 발제 원문 추가 (project3overview.md) — 이창엽
  - 15:35 [#6](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/6) 미션 명세서 v1 초안 · 시험 계획 v1 초안 · contributions.md — 이창엽
  - 16:18 [#7](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/7) Safety Gate 바닥·keepout 충돌 검사 강화 (손가락 두 단 윤곽), 요청 추적 이벤트 — 이창엽
  - 16:18 [#8](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/8) 회차 기록 (run_id·결과·개입·설정 지문), 회차 폴더 한 곳, bag 녹화 정리 — 이창엽
  - 16:19 [#9](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/9) VLA 어댑터: 접근 단계 판정·거부 기록·Safety Gate 경유 (명세 §8) — 이창엽
  - 22:03 [#10](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/10) Nav 장애물 단위 시험 (정지 → 재계획 → 우회·재개) 실물 러너와 판정 도구 — 이창엽
  - 22:03 [#11](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/11) 지표 계산·bag 재현 도구 (tools/metrics), VLA 판정 재계산 — 이창엽
  - 22:08 [#12](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/12) VLM 대상 선택·보류 (정상·모호·부재), 아크릴 반사 필터, 보류 시 이동·집기 차단 — 이창엽
  - 22:09 [#13](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/13) feat: firmware 업로드(Xstring 기준의 펌웨어. 매니퓰레이터는 확인 안됨) — 이창엽
  - 22:09 [#14](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/14) 미션에 VLA 접근 단계 연결: pre-grasp 까지 VLA, 도달 확인 뒤 집기 (명세 §8-1) — 이창엽

## 12-03 (목)

- 회의: 진행 (노션 회의록 체크)
- 팀 진척 (노션): 실측, Lens-O & ACT 연결, Nav2 주행 보정
- **권형중** (개인 일지): 직전 제어 보정 → [#27](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/27)
- **이창엽** (개인 일지): 실측 진행 (버니어 캘리퍼스 + 실측 도구) → [#28](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/28)
- **한지훈** (개인 일지): ACT 학습용 데이터셋 1차 취득 (캔·종이팩·페트 집기 텔레옵) / Lens-0 + ACT 메모리 측정 (VRAM 약 4 GB, 여유)
- **김상화** (개인 일지): Nav2 자율주행: odom 을 엔코더 값만 받도록 수정, LiDAR·엔코더 주기가 일치할 때만 갱신 → [#23](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/23)
- GitHub (병합 시각):
  - 10:47 [#15](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/15) 팀 손목 D435 URDF 적용, 로봇 패키지 저장소 내재화 (vcs 의존 제거) — 권형중
  - 10:49 [#16](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/16) todo 발제 대응 정리, 시험 계획 test_type 이름 복구, 지표 도구 VLM 필드명 — 이창엽
  - 10:49 [#17](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/17) feat: project3 관련 미션 내용 공유, 측정값 반영 — 이창엽
  - 11:36 [#18](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/18) SLAM으로 생성한 자율주행용 arena 맵 추가 — 김상화
  - 11:36 [#19](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/19) 하드웨어 기동 복귀: 휴식 자세(URDF 범위 밖)에서 켜도 팔이 범위 안으로 들어오게 — 이창엽
  - 11:39 [#20](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/20) 경기장 에셋을 project3_isaac_assets 최신판으로 교체 (바닥 수거·닫힌 미로, 로봇 파일 제외) — 이창엽
  - 14:14 [#21](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/21) fix: 휴식 자세에서 바로 기동 (startup_recover 끔, 관절·그리퍼 한계 확장) — 권형중
  - 17:24 [#22](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/22) 제자리 회전 보정 도구: LiDAR ICP 기준 IMU 자이로·회전 중심 실측 — 권형중
  - 17:24 [#23](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/23) Nav2 기반 자율주행 관련 part 추가 — 김상화
  - 17:34 [#24](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/24) 분리수거 물체 USD 에셋 추가 (캔·찌그러진 캔·종이팩·페트병) — 권형중
  - 20:49 [#26](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/26) Nav2 실물 주행: Wi-Fi 중계, 자동 위치 찾기, RViz 경로·MPPI 표시 — 권형중
  - 20:49 [#27](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/27) 직진 보정 도구: LiDAR ICP 기준 엔코더 거리·휨·정지 거리 실측 — 권형중
  - 20:49 [#25](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/25) Nav2 실행방법 정리 — 김상화
  - 21:05 [#28](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/28) 실측 결과 기록 (12-03): 손목 D435·팔 받침·그리퍼·물품·LiDAR·바퀴 간격 — 이창엽
  - 21:55 [#29](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/29) recycle_vla: 어댑터 시험 간헐 실패 수정, 발행자 이름 미확정 시 거부 명시 — 이창엽
  - 21:55 [#30](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/30) 그리퍼 빈손 판정·물품 치수 실측 반영, 측정 도구 버그 수정 — 이창엽
  - 21:57 [#31](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/31) VLM 대상 선택·보류 재계산 도구 (bag 원출력 → 같은 코드로 재판정) — 이창엽

## 12-04 (금)

- 회의: 진행 (노션 회의록 체크) — 파지 때 그리퍼가 물체를 가리는 문제(카메라 팔 관절 제어·파지 최적화=형중), ACT·Minerva 액션 연결(지훈), planner·state 예외처리(창엽), 네트워크 비용(형중). 멘토링: fine tuning → bringup 후 idle 상태 환경, 서버별 health check, 시뮬+실물 학습 데이터
- 팀 진척 (노션): 주행 실습 및 그립 데이터셋 확인
- **이창엽** (개인 일지): 코드 리뷰 후속 수정 (13건), 미션 3계층 상태 머신 설계 → [#54](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/54)
- **한지훈** (개인 일지): 행동궤적 학습데이터 추가 확보 (누운 물체 위주)
- **김상화** (개인 일지): 미션 수행 스크립트 구성 (팀원 로컬 환경에서도 실행) → [#25](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/25)
- GitHub (병합 시각):
  - 09:19 [#32](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/32) 주행 가속 빈손 1.5·운반 0.5 + odom 맞춤 보정 + 12-03 실물 정리 — 권형중
  - 09:19 [#33](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/33) Safety Gate 충돌 판정에 손목 D435·브라켓 몸체 추가 — 이창엽
  - 09:19 [#34](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/34) todo 정리 (12-03): 해결 항목 완료로, 남은 일 중요도 순 표 — 이창엽
  - 09:19 [#35](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/35) 실물 SLAM 지도를 기본으로: Nav2 지도·초기 자세, 미션 경기장 경계, nav_test — 이창엽
  - 11:04 [#38](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/38) 실물 평가 회차는 Safety Gate heartbeat 필수 (Gate 상태 알림 + 미션 시작 검사) — 이창엽
  - 11:05 [#40](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/40) VLM 재계산 시험: #35 뒤 실패하던 옛 기록 채우기 시험 수정 — 이창엽
  - 11:05 [#41](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/41) VLA 어댑터: 같은 창에서 중복·역순 관측 거부 — 이창엽
  - 11:05 [#43](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/43) docs: VLA 입출력 규격 (State·Action·어댑터·미션 연결) — 이창엽
  - 11:06 [#44](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/44) #14 복구: 미션 VLA 접근 단계를 develop 에 병합 (pre-grasp 까지 VLA, 도달 확인 뒤 집기) — 이창엽
  - 11:07 [#45](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/45) VLA·VLM·어댑터: 실물 카메라 입력을 압축 영상으로 기본 전환 (Wi-Fi 대역폭) — 이창엽
  - 11:31 [#36](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/36) 그리퍼 링크 상태 노드 C++ 이식 (로봇 상시 Python 노드 제거) — 권형중
  - 11:32 [#37](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/37) turtlebot3_manipulation_bringup 예전 launch 정리 (로봇 진입점 recycle_bringup 하나로) — 권형중
  - 11:36 [#42](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/42) turtlebot3 패키지 정리: bringup 합치기 + recycle_description·recycle_hardware 이름 변경 (#39 포함) — 권형중
  - 13:49 [#46](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/46) Dynamixel 설정 비교·통일 도구 (팀원 로봇 4대) — 권형중
  - 14:10 [#48](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/48) tools/dxl 후속: U2D2 없이 한 번에 읽기 (opencr_dump.sh) + 항목 3개 추가 — 권형중
  - 15:18 [#47](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/47) feat(act_pick): Lens-0 + ACT 자연어 집기 실행기와 우리 로봇용 설정 — 한지훈
  - 17:09 [#49](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/49) 모터 설정 팀 기준: 기준표 + setup 한 번에 맞추기 + 빌드 때 확인 — 권형중
  - 17:10 [#50](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/50) vlm_verifier: 시작하자마자 죽던 것 수정 (지워진 on_check 복구) — 이창엽
  - 17:11 [#51](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/51) 리뷰 작은 수정: 실물 속도 분리 · replay 시각 0 · 영역 탐지기 검사 · README 실물 순서 — 이창엽
  - 20:33 [#53](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/53) feat(perception): 실물 경기장 바닥 영역 탐지 — search 모드 후보 0 개 해결 — 이창엽
  - 21:09 [#54](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/54) refactor(mission): 미션 FSM 을 Mission/Task/Action 3계층으로 재구성 (팀 설계 문서 이름) — 이창엽
- 개인 일지 기록 없음: 권형중 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-05 (토)

- 회의: 미체크 (회의록에 진행 표시 없음)
- **이창엽** (개인 일지): 미션 3 Master 분리와 패키지 재구성
- **한지훈** (개인 일지): 행동 궤적 데이터 이슈 확인·수정 (명령과 무관하게 파지하는 문제 → ACT env 의존성 강화)
- GitHub (병합 시각):
  - 17:14 [#59](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/59) feat(mission): Mission / Perception / Control 3 master 노드 분리 + 안전 R1~R11 + 원인별 재시도 — 이창엽
  - 21:07 [#60](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/60) refactor(ros2): 모든 패키지를 역할별 묶음 폴더로 (common·mission·perception·control·safety·platform) — 이창엽
- 개인 일지 기록 없음: 권형중, 김상화 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-06 (일)

- 회의: 미체크 (회의록에 진행 표시 없음)
- **이창엽** (개인 일지): 실물 한 줄 실행 launch 구성
- **한지훈** (개인 일지): Lens 추론 값 수정 (전체 마스크 → 중앙선)

## 12-07 (월)

- 회의: 진행 (노션 회의록 체크)
- 팀 진척 (노션): 노드 분리·통합 구성 완료, 주행·그립 최적화 병행
- **이창엽** (개인 일지): 시뮬 경기장 발제 기준 정리와 ACT 집기 연결
- **김상화** (개인 일지): 팔로 둘러보기, 바닥 물건 피해가기 → [#62](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/62)
- GitHub (병합 시각):
  - 10:08 [#57](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/57) feat(sim): ACT 학습 데이터 장면 + 자동 시연 수집기, 손목 카메라 크래시 수정 — 권형중
  - 10:09 [#52](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/52) act_pick: ACT 학습 계획 + 영점 변환·정지 구간 자르기·실기 요약 — 권형중
  - 10:09 [#64](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/64) feat(sim): ACT 수집기에 눕힌 물체·정책 평가 모드, 시뮬 카메라 압축 중계 — 권형중
  - 10:09 [#65](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/65) feat(data_tools): LeRobot 변환에 도착 후 유지 프레임·state 잡음·복제 — 권형중
  - 10:09 [#66](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/66) feat(sim): ACT 수집기에 눕힌 물체·정책 평가 모드, 시뮬 카메라 압축 중계 — 권형중
  - 10:09 [#67](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/67) feat(data_tools): LeRobot 변환에 도착 후 유지 프레임·state 잡음·복제 — 권형중
  - 10:14 [#55](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/55) feat(safety_gate): 스트림 여러 점 궤적 + 실물 스트림·팔 모터 프로파일 launch 인자 — 권형중
  - 10:14 [#56](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/56) feat(act_pick): papimon 실행 옵션·끊김 없는 스트림 접근 + 실물 자동 시연기 — 권형중
  - 10:14 [#63](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/63) feat(act_pick): ACT 접근 + IK 마무리 하이브리드, 실물 자동 시연기 확장 — 권형중
  - 10:14 [#68](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/68) fix(control_master): Release 빌드 링크 실패 — drive_server 에 tf2_geometry_msgs 포함 — 권형중
  - 10:15 [#61](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/61) feat(bringup): 실물 한 줄 실행 — pi_all·laptop_all launch 와 collect.sh — 이창엽
  - 10:20 [#62](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/62) 실물 pa05: 수동 집기 연습, 전체 스캔, 팔 둘러보기 탐색, 바닥 물품 피하기 — 김상화
  - 10:28 [#69](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/69) feat: 액션 결과를 OpenCR 부저로 (/recycle/buzzer) — 권형중
  - 11:12 [#70](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/70) feat(recycle_hardware): 부저를 차례로 울리기 (횟수로 구분) — 권형중
  - 11:13 [#71](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/71) feat: 물체 지도 (ObjectMap) — map 좌표 기억·확정·지움 + 종류별 등록 부저 — 권형중
  - 11:13 [#72](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/72) docs: 12-07 PR 정리와 실물 시험 명령어 — 권형중
  - 12:57 [#74](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/74) feat(act_pick_pa22) 1/6: 바닥 보호·그리퍼 보정·에피소드 재생 모듈 — 한지훈
  - 12:57 [#75](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/75) feat(act_pick_pa22) 2/6: Lens-0 서버와 마스크 중심축 — 한지훈
  - 12:57 [#76](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/76) feat(act_pick_pa22) 3/6: 실물 집기 실행 기록과 성공 라벨 도구 — 한지훈
  - 12:58 [#77](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/77) feat(act_pick_pa22) 4/6: ACT 서버와 집기 실행기(조준·잠금·탐색·스트림) — 한지훈
  - 12:58 [#78](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/78) feat(act_pick_pa22) 5/6: 실행 스크립트 pick.sh·pickd·pickloop — 한지훈
  - 12:58 [#79](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/79) docs(act_pick_pa22) 6/6: README·데이터셋 안내 — 한지훈
  - 13:00 [#80](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/80) fix: pa22 시리즈(#75~#79)를 develop 에 반영 — 권형중
  - 13:50 [#73](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/73) feat: papimon 실물 미션을 ACT 집기로 + 지연·흐름 감시 — 권형중
  - 13:51 [#81](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/81) docs: pa22 집기 시리즈(#74~#80) 정리·병합 기록 — 권형중
  - 16:11 [#84](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/84) fix: rclpy 로거 .warn() → .warning() (Lyrical) — 권형중
  - 16:11 [#85](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/85) fix(perception): 집고 떠나면 그 자리 물체 지도 점을 종류 상관없이 지움 — 권형중
  - 16:11 [#86](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/86) feat(record): bag 에 하드웨어 상태값(배터리 전압 등) 기록 — 권형중
  - 16:11 [#87](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/87) perf(papimon): 탐색 빠르게 (탐지 종이팩만 · 각도마다 6 s · 근처 다시 보기 정면만 · 재관측 대기 10 s) — 권형중
  - 16:11 [#88](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/88) feat(act_pick): real_v5 ACT 모델을 설정 파일로 선택 — 권형중
  - 17:02 [#82](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/82) feat(bringup): Foxglove 브리지 launch 옵션 + 공용 레이아웃 — 권형중
  - 17:03 [#89](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/89) chore(rviz): 실물 RViz 화면 정리 — 권형중
  - 17:03 [#90](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/90) feat(bins): 수거함 위치를 이번 실행의 AprilTag 관측으로 (bin_source live) — 권형중
  - 17:03 [#83](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/83) fix(overview_scan): 실물 수거함 태그 실측값 반영 (깊이 200 mm, 태그 50 mm) — 이창엽
  - 20:51 [#91](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/91) feat(bins): 수거함 위치를 AprilTag 실시간 관측으로 (#90 다시 올림) — 권형중
  - 20:51 [#92](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/92) fix(nav): scan_items 가 뜨자마자 죽던 것 (rclpy Node.clients 이름 충돌) — 권형중
  - 20:51 [#93](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/93) feat(real): 미션 시작 전 준비 확인 + PC Cyclone 고정 피어 탐색 한도 — 권형중
  - 20:51 [#94](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/94) feat(control): 물체 앞 odom 직선이 다른 바닥 물체를 비켜 감 — 권형중
  - 20:52 [#96](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/96) feat(papimon): 집기 흐름 단순화 (재관측 건너뜀·둘러보기 자세 다시 보기·그리퍼 0.012) — 권형중
  - 20:52 [#97](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/97) fix(mission): 수거함 둘레 넣기(#95)를 실시간 수거함 위치·기존 접근 거리에 맞춤, 유리한 자리부터 — 권형중
  - 20:53 [#98](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/98) feat(drive): 물체로 갈 때 바닥 보는 팔 자세 + 이동 중 탐지로 목표 고침 — 권형중
  - 20:53 [#95](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/95) feat(mission): 수거함 둘레 여러 자리 시도 + joint1 을 수거함 쪽으로 돌려 넣기 (bin_path_method: around) — 김상화
  - 20:58 [#99](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/99) fix(real): Cyclone 고정 피어 주소를 지우지 않고 5 s 마다 탐색 — 노드가 로봇과 끝까지 연결 안 되던 원인 — 권형중
- 개인 일지 기록 없음: 권형중, 한지훈 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-08 (화)

- 회의: 진행 (노션 회의록 체크) — 최신 develop 기준으로 각자 part 추가 개발, 세부 커밋 후 즉시 공유
- 팀 진척 (노션): VLA·VLM 모델 및 로봇 최적화
- **이창엽** (개인 일지): 실물 ACT 미션 시험과 실행·로그 수집 체계
- **한지훈** (개인 일지): 실물 데이터 자동화 공정 (10~15 cm 랜덤 위치 pick & place 반복)
- **김상화** (개인 일지): 인지 fine-tuning (깊이로 잰 크기 정보를 분류에 추가)
- GitHub (병합 시각):
  - 11:58 [#100](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/100) fix(pick): ALIGN_BASE 가 집을 물체를 전방 장애물로 보고 멈추지 않게 — 권형중
  - 11:58 [#101](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/101) fix(perception): 수거함 자리의 탐지는 물체로 안 본다 — 권형중
  - 11:58 [#105](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/105) fix: act_runner 시작 즉시 멈춤 + vlm_verifier 로그 예외로 노드 종료 (실물 영향 있음) — 이창엽
  - 13:47 [#106](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/106) feat(real): papimon 탐색 각도·팔 자세 최적화, 3종 탐지·종이벽 제외 및 집기 전 재관측 — 권형중
  - 13:47 [#103](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/103) fix(sim): Isaac 발제 경기장(바닥 수거) 지도·탐지 영역·미션 파라미터 정리 + 팔 토크·에셋 복사 — 이창엽
  - 13:47 [#104](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/104) [시뮬레이션 전용] Isaac 에서 VLM 명령 → 미션 → ACT 집기 (--act) — 실물 미션 경로 변경 없음 — 이창엽
  - 13:50 [#102](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/102) feat(search): 수거함에 넣은 뒤 다음 기억 대상 쪽으로 팔을 돌려 다시 보고 경로를 짬 — 권형중
  - 18:31 [#107](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/107) feat(act_pick_pa22): Depth 3D IK 마무리·자동 세움/누움·근거리 우선·고속 스트리밍 통합 (pa22… — 한지훈
- 개인 일지 기록 없음: 권형중 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-09 (수)

- 회의: 진행 (노션 회의록 체크)
- 팀 진척 (노션): 시뮬레이션 환경 구성 및 로봇 최적화
- **이창엽** (개인 일지): 실물 주행 정지 원인 수정, 수거함 태그·실물 모습 시뮬
- **한지훈** (개인 일지): Lens-0 + ACT 추론 형식 변경·버그 수정 (진행 중)
- **김상화** (개인 일지): VLM 프롬프트 입력 미션 trigger 스크립트 (진행 중)
- GitHub (병합 시각):
  - 09:29 [#109](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/109) fix(bringup): 컬러 압축 영상 JPEG 품질 60 고정 (Wi-Fi 포화 방지) — 권형중
  - 09:29 [#110](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/110) feat(act_pick_pa22): 로봇별 설정으로 팀 집기 코드를 미션에 연결 (papimon 실물 집기 성공) — 권형중
  - 09:29 [#111](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/111) perf(act_pick): 한 번 질문으로 모든 물체 찾고 상자별 분류, Lens 하나를 집기와 공유 — 권형중
  - 09:30 [#112](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/112) fix(nav): 물체 접근에 Nav2, 실측 footprint, 회전 복구 제거, 후진 때 뒤쪽 라이다 확인 — 권형중
  - 09:30 [#113](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/113) fix(mission): perception 설정 응답이 유실되면 3 s 뒤 다시 요청 — 권형중
  - 09:30 [#114](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/114) config(papimon): 12-08 실물 시험에 쓴 미션·속도 설정 — 권형중
  - 15:25 [#115](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/115) papimon 12-09: 벽 검사 통일·주행 멈춤 수정·수거함 먼저 관측 — 권형중
  - 15:26 [#108](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/108) [시뮬레이션 전용] Isaac --act 를 실물 ACT 경로(Lens-0 탐지)와 같게 + 명령 해석 CPU 분담 — 실물 미션 영향 없음 — 이창엽
  - 15:26 [#116](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/116) feat(act_pick): support real_v7c 9D env_3d, mask-shape grasp check, a… — 한지훈
  - 19:53 [#117](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/117) feat(act_pick): real_v7c 자동 사용 + env_3d 카메라 pitch 보정 — 권형중
  - 19:53 [#118](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/118) feat: papimon 실물 미션 변경을 ACT 시뮬레이션에 반영 — 권형중
  - 19:54 [#119](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/119) feat(sim): papimon Safety Gate 시험 프로필 재현 — 권형중
  - 19:55 [#120](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/120) fix(nav): papimon 벽·라이다 inflation 5 cm로 조정 — 권형중
- 개인 일지 기록 없음: 권형중 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-10 (목)

- 회의: 진행 (노션 회의록 체크)
- 팀 진척 (노션): 미션 코드 및 로봇 최적화
- **이창엽** (개인 일지): develop 기준 전환, 명령 하나에 수거 한 번씩, 미션 흐름 확정 → [#121](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/121)
- GitHub (병합 시각):
  - 10:54 [#121](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/121) fix(bringup): D435 켤 때 하드웨어 리셋 옵션 (camera_initial_reset) — 이창엽
  - 12:39 [#122](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/122) feat(speed): 실물 정밀 이동·그리퍼 속도 상향 — 이창엽
  - 14:51 [#123](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/123) fix(safety): 기본 Gate 팔 속도 상한 0.6→1.2 (max_speed 1.0과 맞춤) — 이창엽
  - 14:51 [#124](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/124) fix(lens): 누운 페트병을 can으로 분류하던 문제 — classify 프롬프트에 캔·병 구분 힌트 — 이창엽
  - 14:51 [#125](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/125) feat(act): 탐지 원본 사진 저장 (기본 켬, 최근 20 회차만 유지) — 이창엽
  - 14:51 [#126](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/126) fix(control): 제자리 회전이 목표를 지나치면 한 바퀴 더 돌던 문제 — 이창엽
  - 21:48 [#135](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/135) perf(mission): 실물 전체 스캔 시간 단축 + Foxglove 실행 스크립트 — 김상화
  - 21:48 [#133](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/133) perf(act_pick_pa22): Lens 서버 CUDA Graph 옵션 + 퓨전 커널(fla-core, causal-conv1d) 설치 — 한지훈
  - 21:56 [#136](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/136) feat(solo): pa05 개인 재활용 수거 미션을 solo/ 에 따로 추가 — 김상화
- 개인 일지 기록 없음: 권형중, 한지훈, 김상화 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-11 (금)

- 회의: 미체크 (회의록에 진행 표시 없음)
- 팀 진척 (노션): 미션 코드 및 로봇 최적화, 문서 정리 (진행 중)
- **이창엽** (개인 일지): 시뮬에서 draft PR 미션 흐름 검증 (진행 중)
- GitHub (병합 시각):
  - 11:30 [#137](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/137) feat(config): papimon 팔 둘러보기 속도 0.55 → 1.0 rad/s (열림) — 권형중
  - 14:23 [#139](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/139) feat(solo): 12-11 로컬 변경 반영 (pa05 URDF·넣기 자리·Nav2 inflation) — 김상화
  - 17:42 [#140](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/140) feat(papimon): solo 장점 이식 + 글로벌 경로 주행 + 시험 자동화 (열림) — 권형중
- 개인 일지 기록 없음: 권형중, 한지훈, 김상화 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-12 (토)

- 회의: 미체크 (회의록에 진행 표시 없음)
- GitHub (병합 시각):
  - 17:46 [#143](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/143) feat(pa05): 수거함 지도·스캔 30°·재스캔 방향·집기 직전 종류 재확인 — 김상화
  - 17:46 [#127](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/127) fix(act): 가로로 누운 물체 중심을 9 cm 가깝게 잡던 ik_finish 수정 — 이창엽
  - 17:46 [#128](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/128) fix(control): Pick ALIGN 첫 구간이 차체 뒤면 180° 돌지 않고 후진 — 이창엽
  - 17:46 [#129](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/129) feat(mission): presearch 뒤 중앙 관측 자리로 한 번 (center_view_once) — 이창엽
  - 17:46 [#130](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/130) feat(nav): 물체 지도의 바닥 물품을 Nav2 장애물로 — 이창엽
  - 17:46 [#131](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/131) feat(perception): 경기장 밖 탐지는 물체 지도에 넣지 않음 — 이창엽
  - 17:46 [#132](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/132) feat(mission): 집기 실패 재시도를 근처 다시 보기(Search)로 (재관측 없는 설정) — 이창엽
  - 17:46 [#134](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/134) feat(mission): 전체 스캔 팔 각도를 한 방향으로 훑기 (search 시간 단축) — 이창엽
  - 17:46 [#141](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/141) feat(pa3): 실물 통합 — 무인 ACT 데이터 수집·학습 환경, 바퀴 반전·그리퍼·IK 보정 (Draft #127~#134 포함) — 이창엽
  - 19:18 [#142](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/142) feat(solo): 수거함 넣기 IK·presearch 한 번만·Lens-0 대상 ACT 집기 (pa3) — 이창엽
  - 19:19 [#144](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/144) feat(pa05): 누운 물체 파지 범위·4분할 실행 창·stop 자동 닫기 — 김상화
  - 19:19 [#145](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/145) feat(solo): ACT 집기 실패 뒤처리 — 종류 바로잡기·이유별 재시도·맞춤 실패 ACT·물체 없음 — 김상화
  - 21:11 [#138](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/138) perf(mission): 둘러보기 팔 속도 0.9 rad/s + 팀원 노트북 실행 체크리스트 — 김상화
  - 21:11 [#146](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/146) fix(hardware): OpenCR 통신 한 번 실패로 컨트롤러가 전부 꺼지지 않게 — 연속 실패만 ERROR — 이창엽
  - 21:12 [#147](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/147) feat(pa05): 누운 물체 측정 보완·종이팩 당기기 제외·수거함 재측정 명령 — 김상화
  - 21:12 [#148](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/148) feat(solo): 넣은 뒤 갇히면 떼고 출발·수거함 좌표 고정·바로잡은 종류 기억 — 김상화
  - 21:12 [#149](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/149) feat(solo): 관측 지점 4곳 재스캔 + 누운 물체 맞춤 충돌 줄이기 — 이창엽
  - 21:26 [#150](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/150) chore: develop 반영 — #149 관측 지점 4곳 재스캔·맞춤 실패 뒤 ACT, #138 스캔 속도 — 이창엽
  - 21:29 [#151](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/151) merge: pa05 solo 수정(#145·#148)을 feat/my-integration 에 합침 (열림) — 김상화
  - 21:58 [#152](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/152) fix(solo): 벽 쪽 스캔 건너뛰기·관측 지점 직접 마무리 끔·Ctrl+C 뒤 주행 안 함·Lens 대상 위치는 깊이 덩어리로 — 이창엽
  - 23:02 [#155](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/155) fix(lv3): stop 끝에 노트북 FastDDS 공유메모리 정리 (열림) — 김상화
- 개인 일지 기록 없음: 권형중, 이창엽, 한지훈, 김상화 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.

## 12-13 (일)

- 회의: 미체크 (회의록에 진행 표시 없음)
- GitHub (병합 시각):
  - 19:25 [#153](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/153) fix(solo): too close 재시도·긴 축 허용, pa3 전용 값을 팀 기본값으로, 노트북 가벼운 녹화 — 이창엽
  - 19:25 [#154](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/154) fix(act): 누운 투명 페트는 깊이 없으면 마스크로 위치 · 맞춤 실패 뒤 먼 물체는 다가가서 ACT · Lens 중복 합침 — 이창엽
  - 19:32 [#157](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/157) revert(map): 칸막이 끝 연장 되돌림 (열림) — 이창엽
  - 22:25 [#158](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/158) docs: 제출 자료 색인·팀 시험 기록, README·구조·명세 현황 갱신 — 권형중
  - 22:26 [#159](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/159) develop to main — 권형중
  - 22:36 [#160](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/160) docs: 12-13 기준 현황 갱신 (KNOWN_ISSUES·test_plan·todo·제출 색인) — 권형중
  - 22:37 [#161](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/161) release: develop → main (12-13 문서 현황 갱신 반영) — 권형중
  - 22:37 [#162](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/162) docs: 시연 커밋 번호 e988ae7 기록 (코드 기준) — 권형중
  - 22:48 [#163](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/163) docs: pa05 시험 기록·VLM 보류 구현 현황 반영, overview2 스냅샷 안내 — 권형중
  - 22:49 [#164](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/164) docs: contributions 팀원 섹션 초안 (GitHub 기록 기준) — 권형중
  - 22:49 [#165](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/165) docs(spec): 허용 오차를 실물 시험 근거로 채움 (제안, 승인 전) — 권형중
- 개인 일지 기록 없음: 권형중, 이창엽, 한지훈, 김상화 — **추정**: 이 날 팀 공동 작업(시험·재시도·구두 리뷰·병합 확인)에 참여했고, 개별 기록은 PR·회의 외에는 남아 있지 않다.
