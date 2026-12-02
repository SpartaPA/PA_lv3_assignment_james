# OpenCR 펌웨어 V261126F3 (turtlebot3_manipulation_fast)

Waffle Pi + OpenMANIPULATOR-X 용 turtlebot3_manipulation 펌웨어 수정판.
- 통신 지연 단축 (3 ms 대, 50 Hz 제어)
- 시작음 짧게, 그리퍼 설정 변경 (모드 5 / 80)
- md5: 302e94988e5c2c2b7ae216fa0c515544  turtlebot3_manipulation_fast.opencr

## 올리는 법 (Raspberry Pi 64bit 기준)
1. 로봇 드라이버(robot.launch.py)를 먼저 끈다.
2. 실행:
   chmod +x opencr_ld_shell_arm64
   ./opencr_ld_shell_arm64 /dev/ttyACM0 115200 turtlebot3_manipulation_fast.opencr 1
   (x86 노트북에 USB로 꽂았으면 opencr_ld_shell_x86 사용)
3. 실패하면 부트로더 모드: SW2 를 누른 채 RESET 을 눌렀다 떼고, SW2 를 뗀 뒤 2번 다시 실행.
4. 끝나면 짧은 멜로디가 나고 보드가 재시작된다.

## 원본 소스
공식 turtlebot3_manipulation 펌웨어(V221004R1)에 *.patch 를 적용해 빌드한 것.
