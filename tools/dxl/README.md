# tools/dxl — 로봇별 Dynamixel 설정 맞추기

사용법은 `dxl_check.py` 맨 위 설명을 따른다 (`dump` / `compare` / `apply`, U2D2 없으면 `opencr_dump.sh`).

## 주의: apply 후에도 로봇마다 값이 다를 수 있다 → 각자 확인·미세 조정

`apply`는 EEPROM 설정(모드·제한값 등)만 기준(`robots/papimon.json`)에 맞춘다. 아래 항목은 로봇마다 다를 수 있으니
저장소 기본값을 그대로 믿지 말고 각자 실물에서 확인한 뒤 미세 조정한다.

- **관절 영점**: 같은 자세에서도 `/joint_states` 값이 로봇마다 다를 수 있다 (혼 조립 각도 등).
  예: 12-04 한 로봇은 Homing Offset이 모두 0인데도 ㄱ자 자세(이론상 모두 0)에서 j1~j3이 약 ±45° 로 읽혔다.
- **관절·그리퍼 한계** (`recycle_bot.ros2_control.xacro`, URDF): 내 로봇의 휴식 자세나 그리퍼 닫힘 값이
  범위 밖이면 bringup 직후 해당 컨트롤러가 꺼진다. `ros2 control list_controllers` 로 5개 모두 active 인지 확인.
- **그리퍼 기준값**: 부팅(OpenCR 재시작)마다 닫힘 값이 바뀔 수 있다. 세션마다 손으로 닫은 값을 읽어 기준으로 쓴다.
- **Homing Offset**: `apply`는 기본으로 쓰지 않는다 (`--with-homing` 일 때만). 로봇별 보정일 수 있음.

확인 순서(권장): bringup → 컨트롤러 5개 active → 휴식 자세·그리퍼 닫힘 값 읽기 → `/arm_task home` → 같은 자세 반복.
