#!/usr/bin/env bash
# 자연어로 실물 로봇에 명령 (sim/say.sh 와 같은 해석·확인·안전 규칙). 노트북에서 실행.
#   ROS 는 로봇 도메인 (sim/sim.local.env 의 REAL_DOMAIN_ID·REAL_HOST), 장소는 실물 SLAM 지도 좌표,
#   카메라 질문은 압축 영상 (/camera/color/image_raw/compressed, Wi-Fi).
# 로봇(Pi)에서 bringup 이 떠 있어야 한다. 이동(go)은 Nav2, 수거(collect·mission_start)는 미션이 떠 있어야 한다.
#   sim/say_real.sh --dry-run "캔 수거함 앞으로 가"   # 해석만 (로봇·ROS 불필요)
#   sim/say_real.sh "멈춰"                            # 미션 정지 (바로)
#   sim/say_real.sh "위험해!"                         # E-stop (바로, 해제는 사람이 /safety/reset)
#   sim/say_real.sh "앞에 뭐가 보여?"                 # 손목 카메라 장면 질문
#   sim/say_real.sh "전체 스캔해"                     # 팔 들고 둘러 찍기 → 수거함 태그·쓰레기 지도·경로
#                                                     (태그를 다 못 찾으면 수거함 앞 두 번째 자리로 바퀴 이동, tools/overview_scan)
# 경기장 벽이 앞뒤 대칭이라 지도와 에셋 방향이 180° 다를 수 있다 → 수거함이 반대편이면 REAL_FLIP=1 (sim.local.env).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
export REAL_ROBOT=1 SAY_FRAME=real
export CAMERA_TOPIC="${CAMERA_TOPIC:-/camera/color/image_raw/compressed}"
export LV3_RUN_DIR="${LV3_RUN_DIR:-$HOME/lv3_runs}"   # mission_manager 기본 log_dir 과 같은 곳
exec "$HERE/say.sh" "$@"
