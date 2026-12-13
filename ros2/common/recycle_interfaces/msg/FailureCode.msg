# Master 간 action result 의 실패 원인 (result.code 에 이 상수 중 하나). value 는 이 메시지를 따로 보낼 때만 쓴다.
# 사람이 읽는 사유는 result.reason, 실패한 단계는 result.failed_step ("Task/ACTION" 또는 서버 단계 이름).
uint16 NONE = 0            # 성공
uint16 CANCELED = 1        # 클라이언트 취소 (정지·E-stop·보류·새 goal 로 대체)
uint16 BUSY = 2            # 다른 goal 이 아직 끝나지 않음
uint16 INVALID_GOAL = 3    # goal 값이 잘못됨 (모르는 mode·빈 종류 등)
uint16 STALE_INPUT = 4     # 입력(물체 pose 등)이 너무 오래됨
uint16 TF_FAIL = 5         # 좌표 변환 실패
uint16 TIMEOUT = 6         # 서버 쪽 시간 초과
uint16 ODOM_LOST = 7
uint16 SCAN_LOST = 8
uint16 BLOCKED = 9         # 전방 장애물로 진행 못 함
uint16 NAV_FAILED = 10
uint16 STALLED = 11        # 바퀴가 돌아도 움직이지 않음
uint16 DROPPED = 12        # 운반 중 떨어뜨림
uint16 NO_TARGET = 13      # 조건을 통과한 대상 없음 (Search 정상 종료)
uint16 HOLD = 14           # VLM 대상 선택 보류 (모호·부재·VLM 오류·필터 충돌)
uint16 VLM_REJECTED = 15   # VLM 이 대상 아님으로 판단
uint16 VLM_ERROR = 16      # VLM 서비스 없음·시간 초과·판단 불가
uint16 TARGET_MOVED = 17   # 재관측 위치 흔들림이 큼
uint16 ARM_FAILED = 18
uint16 VLA_FAILED = 19
uint16 GRASP_EMPTY = 20    # 집은 뒤 빈손
uint16 RELEASE_FAILED = 21
uint16 NOT_IN_BIN = 22     # 놓은 뒤 확인: 원위치에 아직 있음·수거함 안에 안 보임
uint16 UNOBSERVED = 23     # 관측 프레임 부족 (판단 불가)
uint16 SAFETY_STOP = 24    # E-stop
uint16 INTERLOCK = 25      # 팔–바퀴 인터록
uint16 LEASE_EXPIRED = 26  # 클라이언트(mission) 생존 신호(/mission/status) 가 lease_s 넘게 없음
uint16 CONFIG_ERROR = 27
uint16 MASTER_LOST = 28    # 하위 Master (control·perception) 상태 토픽 (/control/status · /perception/status) 이 끊김 = 서버 사망으로 봄
uint16 value
