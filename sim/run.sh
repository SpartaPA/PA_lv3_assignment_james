#!/usr/bin/env bash
# Isaac Sim + ROS 2 스택 + (선택) Ollama VLM 으로 분리수거 미션을 한 번 돌리고 결과를 요약한다.
#
#   sim/run.sh                       # 기본 시나리오, 창 없이, VLM 기록만
#   sim/run.sh --gui                 # Isaac 창 보기 (X11 필요, sim/README.md)
#   sim/run.sh --scenario basic --vlm-enforce --timeout 1800
#   sim/run.sh --no-mission          # 장면·스택만 띄워 두고 직접 시험 (Ctrl-C 로 정리)
#
# 옵션
#   --scenario NAME   sim/scenarios/NAME.json (기본 basic)
#   --gui             Isaac 을 창으로 실행
#   --no-vlm          VLM 노드 없이
#   --vlm-enforce     VLM 이 아니라고 하면 그 목표 제외 (기본: 기록만)
#   --no-mission      미션 자동 시작 안 함
#   --no-build        ROS 워크스페이스 빌드 건너뜀
#   --record          rosbag 기록 (sim/runs/<시각>/bag)
#   --timeout SEC     미션 최대 시간 (기본 1800, 시뮬레이션 시간 아님 — 실제 시간)
#   --keep            끝나도 컨테이너·프로세스를 남겨 둠
#   --pick-test       팔 단독 파지 시험: 인식·이동 없이 실제 물체 위치로 PICK (sim/pick_test.py)
#                     예) sim/run.sh --pick-test --scenario pick_pet --trials 5 --offsets 0,0.005,-0.005
#   --act             미션 PICK 을 ACT 로 (발제 경기장만, 기본 꺼짐): 차체 정렬 뒤 Lens-0 조준 + ACT 로 집고 미션이 이어서 수거함에.
#                     act_pick_server(시뮬레이션 래퍼)·act_handover 를 같이 띄우고 끔. sim/act_data/README.md "미션에서 ACT 집기"
#                     환경 변수 ACT_ENV (기본 ~/act_pick_env/env.bash: ACT_PY·LENS_PY·ACT_CKPT), SIM_ACT_CKPT (체크포인트 바꾸기),
#                     SIM_ACT_PARAMS=<yaml> (sim/config/act_pick_sim.yaml 위에 덧씌움, 예: 팀 실물 모델 joint_offset),
#                     docker 모드: SIM_ACT_SHARE (호스트·ROS 컨테이너가 같은 경로로 보는 폴더, Lens 사진), SIM_ACT_PORT·SIM_LENS_PORT
#   --papimon-gate    --act 에서 papimon 실물 시험의 팔·그리퍼 Gate 설정 사용
#   환경 변수 SAFETY_STREAM=1   Safety Gate 연속 스트림 모드 켜기 (VLA 실행기 시험용, 기본 꺼짐)
#   환경 변수 SIM_SAFETY_PARAMS=<yaml>  Safety Gate 설정 파일 바꾸기 (예: ACT 학습 데이터 수집은 실물과 같은
#                               tools/act_pick/cfg/safety_gate_nocollision.yaml, sim/act_data/README.md)
#   환경 변수 VLA_APPROACH=1    연습 회차도 PICK 앞 VLA 접근 (mission use_vla_approach, 기본 꺼짐. 평가 회차는 항상). VLA 실행기·어댑터는
#                               따로 띄운다: sim/vla.sh --serve (sim/README.md "미션에서 VLA 접근")
#
# 실행 방식은 sim/sim.env 의 ROS_MODE·ISAAC_MODE (native = docker 없이 직접 설치, 팀 기본). sim/common.sh 참고.
#
# 결과: sim/runs/<시각>/ (로그, 미션 JSONL, 요약 summary.txt). 종료 코드 0 = 모든 물체가 맞는 수거함에.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$HERE")"
source "$HERE/common.sh"   # sim.env · sim.local.env, SIM_MODE, ROS_WORK · ISAAC_WORK, ENV_ROS, ros_sh

SCENARIO=basic GUI=0 VLM=1 ENFORCE=0 MISSION=1 BUILD=1 RECORD=0 TIMEOUT=1800 KEEP=0
PICKTEST=0 TRIALS=3 OFFSETS=0 ACT=0 PAPIMON_GATE=0
while [ $# -gt 0 ]; do
  case "$1" in
    --scenario) SCENARIO="$2"; shift ;;
    --gui) GUI=1 ;;
    --no-vlm) VLM=0 ;;
    --vlm-enforce) ENFORCE=1 ;;
    --no-mission) MISSION=0 ;;
    --no-build) BUILD=0 ;;
    --record) RECORD=1 ;;
    --timeout) TIMEOUT="$2"; shift ;;
    --keep) KEEP=1 ;;
    --pick-test) PICKTEST=1; VLM=0 ;;
    --trials) TRIALS="$2"; shift ;;
    --offsets) OFFSETS="$2"; shift ;;
    --act) ACT=1 ;;
    --papimon-gate) PAPIMON_GATE=1 ;;
    -h|--help) sed -n '2,31p' "$0"; exit 0 ;;
    *) echo "알 수 없는 옵션: $1" >&2; exit 2 ;;
  esac
  shift
done
SCENARIO_FILE="$HERE/scenarios/$SCENARIO.json"
[ -f "$SCENARIO_FILE" ] || { echo "시나리오 없음: $SCENARIO_FILE" >&2; exit 2; }
# 발제 경기장은 AMCL 이 시작 구역(0.55, 0.55)에서 출발한다고 가정한다. 다른 곳에 놓으면 위치 추정이 틀려
# Nav2 가 어디로도 경로를 못 만든다 (2026-12-01: 페트병 앞에서 시작 → 모든 구역 code 6). 팔 단독 시험만 예외
if [ "$PICKTEST" = 0 ] && grep -q '"robot_start"' "$SCENARIO_FILE" && grep -q '"world": *"project3"' "$SCENARIO_FILE"; then
  echo "시나리오 $SCENARIO 는 로봇을 시작 구역이 아닌 곳에 놓습니다 (robot_start). 주행이 있는 실행에서는 쓰지 마세요" >&2
  echo "(위치 추정이 시작 구역을 가정해 Nav2 가 실패함). 팔 단독 시험이면 --pick-test 를 붙이세요." >&2
  exit 2
fi
if [ "$PAPIMON_GATE" = 1 ]; then
  [ "$ACT" = 1 ] || { echo "--papimon-gate 는 --act 와 함께 사용하세요" >&2; exit 2; }
  [ -z "${SIM_SAFETY_PARAMS:-}" ] || {
    echo "--papimon-gate 와 SIM_SAFETY_PARAMS 는 동시에 지정할 수 없습니다" >&2; exit 2;
  }
  SIM_SAFETY_PARAMS="$ROS_WORK/act/papimon_safety_gate.yaml"
  SAFETY_STREAM=1  # robot.launch.py 의 stream.enabled 인자도 실물 프로필과 맞춘다
fi
if [ "$ACT" = 1 ]; then  # ACT 집기 (sim/act_data/README.md "미션에서 ACT 집기")
  grep -q '"world": *"project3"' "$SCENARIO_FILE" || { echo "--act 는 발제 경기장 시나리오 (world project3) 만" >&2; exit 2; }
  [ "$PICKTEST" = 0 ] || { echo "--act 와 --pick-test 는 같이 못 씀" >&2; exit 2; }
  ACT_ENV="${ACT_ENV:-$HOME/act_pick_env/env.bash}"
  [ -f "$ACT_ENV" ] || { echo "--act: ACT·Lens 환경 없음: $ACT_ENV (tools/act_pick/install.sh, 또는 ACT_ENV=<env.bash>)" >&2; exit 2; }
  ACT_CKPT_USE="${SIM_ACT_CKPT:-$(source "$ACT_ENV"; echo "${ACT_CKPT:-}")}"
  [ -n "$ACT_CKPT_USE" ] || { echo "--act: ACT 체크포인트 없음 ($ACT_ENV 의 ACT_CKPT 또는 SIM_ACT_CKPT)" >&2; exit 2; }
  [ -z "${SIM_ACT_PARAMS:-}" ] || [ -f "$SIM_ACT_PARAMS" ] || { echo "--act: SIM_ACT_PARAMS 파일 없음: $SIM_ACT_PARAMS" >&2; exit 2; }
  # Gate: 바닥 ACT 집기라 충돌 근사 검사 끔, 스트림 모드 끔 (sim/config/safety_gate_act.yaml 머리말). 직접 주면 그 파일
  SIM_SAFETY_PARAMS="${SIM_SAFETY_PARAMS:-$ROS_WORK/act/sim/config/safety_gate_act.yaml}"
  # 실물 ACT 경로와 같이 VLM 은 Lens-0 (탐지·집기). Ollama VLM 확인·대상 선택은 쓰지 않는다 (mission_real_manual.yaml
  # use_vlm·vlm_select.enabled false). Ollama 는 명령 해석(sim/say.sh)만, GPU 대신 CPU 로 (아래 ACT_MARK)
  VLM=0
fi
# --act 실행 중 표시: sim/say.sh 가 보고 명령 해석 모델을 CPU 로 (SAY_NUM_GPU=0 — Lens-0 가 GPU 를 쓰므로)
ACT_MARK="${TMPDIR:-/tmp}/lv3-sim-$(id -un).act"
if [ "$SIM_MODE" = docker ]; then  # 호스트에서 컨테이너들을 docker exec 로 제어
  command -v docker >/dev/null || { echo "docker 명령이 없음 — 호스트 터미널에서 실행하세요 (또는 sim.env 를 native 로)" >&2; exit 2; }
else  # native: 설치 확인
  [ -f "$ROS_WS/install/setup.bash" ] || { echo "ROS 워크스페이스 없음: $ROS_WS/install/setup.bash (sim.env 의 LV3_WS, colcon build 먼저)" >&2; exit 2; }
  [ -x "$ISAAC_PYTHON" ] || { echo "Isaac Sim 파이썬 없음: $ISAAC_PYTHON (sim.env 의 ISAAC_PYTHON)" >&2; exit 2; }
fi
# 한 번에 하나만: 두 실행이 같은 컨테이너를 정리·재시작하며 서로의 스택을 끊었다 (Nav2 "Goal was rejected")
exec 9>"${TMPDIR:-/tmp}/lv3-sim-$(id -un).lock"
flock -n 9 || { echo "sim/run.sh 가 이미 실행 중 — 그 터미널에서 Ctrl-C 로 끝낸 뒤 다시 실행하세요 (pgrep -af sim/run.sh)" >&2; exit 2; }
rm -f "$ACT_MARK"  # 강제 종료된 이전 --act 실행이 남긴 표시

RUN="$HERE/runs/$(date +%Y%m%d_%H%M%S)_$SCENARIO"
mkdir -p "$RUN"
log() { echo "[sim $(date +%H:%M:%S)] $*" | tee -a "$RUN/run.log"; }
die() { log "중단: $*"; exit 1; }

# ---------------------------------------------------------------- 실행 환경 준비
CREATED=()
if [ "$SIM_MODE" = docker ]; then
  ensure_container() {  # 이름 이미지 추가인자...
    local name="$1" image="$2"; shift 2
    if [ "$(docker inspect -f '{{.State.Running}}' "$name" 2>/dev/null)" = true ]; then return; fi
    if docker inspect "$name" >/dev/null 2>&1; then docker start "$name" >/dev/null; return; fi
    docker image inspect "$image" >/dev/null 2>&1 || die "이미지 없음: $image (docker/setup.sh 먼저)"
    docker run -d --name "$name" --gpus all --network host --ipc host "$@" --entrypoint bash "$image" \
      -c 'sleep infinity' >/dev/null
    CREATED+=("$name")
  }
  if [ "$ISAAC_MODE" = image ]; then
    [ "$ACCEPT_EULA" = Y ] || die "공식 Isaac Sim 이미지는 라이선스 동의가 필요합니다. docker/docker.env 의 링크를 읽고 sim/sim.local.env 에 ACCEPT_EULA=Y, PRIVACY_CONSENT=Y 를 적으세요."
    ensure_container "$ISAAC" "$ISAAC_IMAGE" -e ACCEPT_EULA="$ACCEPT_EULA" -e PRIVACY_CONSENT="${PRIVACY_CONSENT:-N}" \
      -e DISPLAY="${DISPLAY:-}" -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
      -v lv3-isaac-cache:/isaac-sim/kit/cache -v lv3-isaac-glcache:/root/.cache/nvidia/GLCache \
      -v lv3-isaac-ov:/root/.cache/ov
  else
    docker start "$ISAAC" >/dev/null 2>&1 || die "Isaac 컨테이너 없음: $ISAAC"
  fi
  if [ "$ROS_MODE" = image ]; then ensure_container "$ROSC" "$ROS_IMAGE"
  else docker start "$ROSC" >/dev/null 2>&1 || die "ROS 컨테이너 없음: $ROSC"; fi
  for c in "$ROSC" "$ISAAC"; do  # 백그라운드 프로세스를 자기 그룹으로 띄우는 데 필요 (docker_bg)
    docker exec "$c" sh -c 'command -v setsid' >/dev/null 2>&1 || die "컨테이너 $c 에 setsid 없음 (util-linux)"
  done
  # 컨테이너의 Isaac 은 Lyrical 이 없어 내장 Jazzy 브리지로 통신한다
  ENV_ISAAC="export ROS_DOMAIN_ID=$SIM_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH=\${LD_LIBRARY_PATH:-}:/isaac-sim/exts/isaacsim.ros2.core/jazzy/lib"
  ISAAC_PY=/isaac-sim/python.sh
  log "Isaac=$ISAAC ROS=$ROSC 시나리오=$SCENARIO 도메인=$SIM_DOMAIN_ID(localhost)"
else
  # 직접 설치: Isaac Sim 파이썬이 Lyrical rclpy 로 바로 통신 (upstream README "Isaac Sim" 과 같은 방식)
  ENV_ISAAC="$ENV_ROS; export PYTHONPATH=\${PYTHONPATH:-}:/usr/lib/python3/dist-packages"
  ISAAC_PY="$ISAAC_PYTHON"
  log "직접 설치 (native) 워크스페이스=$ROS_WS Isaac=$ISAAC_PYTHON 시나리오=$SCENARIO 도메인=$SIM_DOMAIN_ID(localhost)"
fi

# 명령 실행: ROS 쪽 / Isaac 쪽. *_bg 는 백그라운드 (로그는 작업 폴더의 <이름>.log)
# 띄운 프로세스 그룹(PGID)을 파일에 적어 두고 정리할 때 그 그룹만 끝낸다 (같은 PC·컨테이너의 남의 ROS 프로세스는 건드리지 않음).
#   native: 호스트의 $SIM_WORK/*.pgids
#   docker: 컨테이너 안 파일 (ROS = $ROS_WORK/ros.pgids, Isaac = $ISAAC_WORK/isaac.pgids). 작업 폴더는 stop_all 뒤에 지우고
#           다시 만들므로, 이전 실행이 남긴 파일은 시작할 때의 stop_all 이 먼저 읽어 정리한다.
if [ "$SIM_MODE" = native ]; then
  BG_PGIDS="${SIM_WORK:-/tmp}/ros.pgids"
  ISAAC_PGIDS="${SIM_WORK:-/tmp}/isaac.pgids"
else
  BG_PGIDS="$ROS_WORK/ros.pgids"
  ISAAC_PGIDS="$ISAAC_WORK/isaac.pgids"
fi
isaac_sh() {
  if [ "$SIM_MODE" = native ]; then bash -c "$ENV_ISAAC; $1"
  else docker exec "$ISAAC" bash -c "$1"; fi
}
# docker: 컨테이너 안에서 명령을 setsid 로 새 프로세스 그룹에 띄우고 PGID 를 컨테이너 안 파일에 적는다. PGID 를 출력.
# 그룹에는 LV3SIM_PG=<pgid 파일> 환경 변수를 붙여 둔다 → 정리할 때 PGID 가 남의 프로세스로 재사용됐는지 확인 (stop_groups_in).
# docker exec -d 대신 기다리는 exec 안에서 & 로 띄워, 돌아왔을 때 PGID 가 이미 파일에 있다 (곧바로 정리돼도 놓치지 않음).
docker_bg() {  # 컨테이너 pgid파일 명령 [docker exec 옵션...]
  local c="$1" f="$2" cmd="$3"; shift 3
  docker exec "$@" "$c" bash -c 'LV3SIM_PG="$2" setsid bash -c "$1" < /dev/null > /dev/null 2>&1 &
    echo $! >> "$2"; echo $!' _ "$cmd" "$f"
}
ros_bg() {  # 이름 명령
  if [ "$SIM_MODE" = native ]; then
    setsid bash -c "$ENV_ROS; $2 > $ROS_WORK/$1.log 2>&1" < /dev/null > /dev/null 2>&1 &
    echo "$!" >> "$BG_PGIDS"; eval "BGPID_$1=$!"
  else
    local g
    g="$(docker_bg "$ROSC" "$BG_PGIDS" "$ENV_ROS; $2 > $ROS_WORK/$1.log 2>&1")" || die "ROS 컨테이너에서 $1 시작 실패"
    eval "BGPID_$1=$g"
  fi
}
ros_has() {  # 정규식 파일 — ROS 작업 폴더의 로그에 있나
  if [ "$SIM_MODE" = native ]; then grep -qE "$1" "$ROS_WORK/$2" 2>/dev/null
  else docker exec "$ROSC" grep -qE "$1" "$ROS_WORK/$2" 2>/dev/null; fi
}
isaac_has() {
  if [ "$SIM_MODE" = native ]; then grep -qE "$1" "$ISAAC_WORK/$2" 2>/dev/null
  else docker exec "$ISAAC" grep -qE "$1" "$ISAAC_WORK/$2" 2>/dev/null; fi
}
ros_put() {  # 표준 입력 → ROS 작업 폴더의 파일
  if [ "$SIM_MODE" = native ]; then cat > "$ROS_WORK/$1"
  else docker exec -i "$ROSC" bash -c "cat > $ROS_WORK/$1"; fi
}
ros_untar() {  # 표준 입력 tar → ROS 작업 폴더/하위
  if [ "$SIM_MODE" = native ]; then mkdir -p "$ROS_WORK/$1" && tar -x -C "$ROS_WORK/$1"
  else docker exec "$ROSC" mkdir -p "$ROS_WORK/$1" && docker exec -i "$ROSC" tar -x -C "$ROS_WORK/$1"; fi
}
isaac_untar() {
  if [ "$SIM_MODE" = native ]; then mkdir -p "$ISAAC_WORK/$1" && tar -x -C "$ISAAC_WORK/$1"
  else docker exec "$ISAAC" mkdir -p "$ISAAC_WORK/$1" && docker exec -i "$ISAAC" tar -x -C "$ISAAC_WORK/$1"; fi
}

# ---------------------------------------------------------------- 정리
stop_groups() {  # native: 파일에 적힌, 이 스크립트가 띄운 프로세스 그룹만 INT → KILL (남의 프로세스는 건드리지 않음)
  local f="$1" g
  [ -f "$f" ] || return 0
  for g in $(cat "$f"); do kill -INT -- "-$g" 2>/dev/null || true; done
  sleep 3
  for g in $(cat "$f"); do kill -KILL -- "-$g" 2>/dev/null || true; done
  rm -f "$f"
}
# docker: stop_groups 와 같되 컨테이너 안 파일의 그룹. (예전처럼 pgrep -f 패턴으로 끄면 같은 컨테이너의 다른 사람·다른
# 세션 ros2 프로세스까지 죽었다 → 이 스크립트가 띄운 그룹만.) 컨테이너가 재시작돼 PID 가 재사용됐을 수 있으므로,
# 그룹 리더가 살아 있으면 LV3SIM_PG 표식이 있는 그룹만 끈다. 리더가 없으면 그 PGID 는 재사용될 수 없어 (남은 것은 원래 그룹) 끈다.
stop_groups_in() {  # 컨테이너 pgid파일
  docker exec "$1" bash -c '
    f="$1"; [ -f "$f" ] || exit 0
    gs=""
    for g in $(cat "$f"); do
      case "$g" in ""|*[!0-9]*) continue ;; esac
      if [ ! -e "/proc/$g" ] || grep -qaF -- "LV3SIM_PG=$f" "/proc/$g/environ" 2>/dev/null; then gs="$gs $g"; fi
    done
    for g in $gs; do kill -INT -- "-$g" 2>/dev/null; done
    if [ -n "$gs" ]; then
      sleep 3
      for g in $gs; do kill -KILL -- "-$g" 2>/dev/null; done
    fi
    rm -f "$f"
    exit 0' _ "$2" 2>/dev/null || true
}
stop_ros() {
  if [ "$SIM_MODE" = native ]; then stop_groups "$BG_PGIDS"; else stop_groups_in "$ROSC" "$BG_PGIDS"; fi
}
stop_all() {
  if [ "$SIM_MODE" = native ]; then stop_groups "$BG_PGIDS"; stop_groups "$ISAAC_PGIDS"
  else stop_groups_in "$ROSC" "$BG_PGIDS"; stop_groups_in "$ISAAC" "$ISAAC_PGIDS"; fi
}
collect_logs() {  # 작업 폴더 → sim/runs/<시각>/
  if [ "$SIM_MODE" = native ]; then
    cp -r "$ROS_WORK/." "$RUN/" 2>/dev/null || true
    cp "$ISAAC_WORK/out/scene.log" "$RUN/scene.log" 2>/dev/null || true
  else
    docker cp "$ROSC:$ROS_WORK/." "$RUN/" >/dev/null 2>&1 || true
    docker cp "$ISAAC:$ISAAC_WORK/out/scene.log" "$RUN/scene.log" >/dev/null 2>&1 || true
  fi
}
cleanup() {
  local rc=$?
  trap - EXIT INT TERM  # INT/TERM 안의 exit 가 EXIT 로 cleanup 을 한 번 더 부르지 않게
  log "정리 중..."
  collect_logs
  if [ "$KEEP" = 0 ]; then
    stop_all
    for c in "${CREATED[@]}"; do docker rm -f "$c" >/dev/null 2>&1 || true; done
    [ -n "${ACT_BRIDGE_PGIDS:-}" ] && stop_groups "$ACT_BRIDGE_PGIDS"  # 호스트 ACT·Lens 중계 (--act, docker)
  fi
  rm -f "$ACT_MARK"
  # --act docker: Lens 사진·집기 기록은 호스트·컨테이너 공유 폴더에 → 회차 폴더로 복사
  [ -n "${ACT_SHARE_RUN:-}" ] && [ -d "$ACT_SHARE_RUN" ] && cp -r "$ACT_SHARE_RUN" "$RUN/act_runs" 2>/dev/null || true
  log "결과: $RUN"
  exit $rc
}
trap cleanup EXIT INT TERM
[ "$SIM_MODE" = native ] && mkdir -p "$SIM_WORK"
stop_all  # 이전 실행 잔여물
# 강제 종료된 이전 실행이 남긴 Fast DDS 공유 메모리 포트(좀비)를 지운다. 2026-12-07 Isaac (docker): 좀비 포트 31개가 쌓인
# 컨테이너에서 control_master → Safety Gate 토픽 (/arm_controller/joint_trajectory, 팔 둘러보기) 이 Gate 에 닿지 않아
# Search/DETECT_ITEMS 가 매번 시간 초과 (같은 토픽을 ros2 topic pub 로 보내면 닿음). 정리 뒤 다시 실행하면 정상.
# 'shm clean' 은 쓰는 프로세스가 없는 것만 지운다 (실행 중인 다른 ROS 프로세스에는 영향 없음)
ros_sh "fastdds shm clean" >/dev/null 2>&1 || true

# ---------------------------------------------------------------- 빌드·준비
if [ "$BUILD" = 1 ]; then
  if [ "$SIM_MODE" = native ]; then
    log "ROS 워크스페이스 빌드 ($ROS_WS)"
    (cd "$ROS_WS" && source /opt/ros/lyrical/setup.bash && colcon build --symlink-install \
      --base-paths "$ROOT/ros2" \
      --packages-up-to recycle_bringup recycle_mission recycle_perception recycle_perception_py topic_based_ros2_control) \
      > "$RUN/build.log" 2>&1 || die "빌드 실패 ($RUN/build.log)"
  else
    log "ROS 워크스페이스 빌드 (컨테이너 $ROSC)"
    XACRO_DOCKER="$ROSC" CONTAINER_WS="$ROS_WS" "$ROOT/docker/container_build.sh" \
      --packages-up-to recycle_bringup recycle_mission recycle_perception recycle_perception_py topic_based_ros2_control \
      > "$RUN/build.log" 2>&1 || die "빌드 실패 ($RUN/build.log)"
  fi
fi
log "Isaac 용 URDF 생성 (tools/export_urdf.py)"
ros_sh "rm -rf $ROS_WORK && mkdir -p $ROS_WORK && \
  python3 $ROOT/tools/export_urdf.py $ROS_WORK/robot_isaac.urdf" || die "URDF 생성 실패"
isaac_sh "rm -rf $ISAAC_WORK && mkdir -p $ISAAC_WORK/out"
if [ "$SIM_MODE" = native ]; then
  # 같은 파일 시스템: 브리지·장면 파일을 저장소에서 바로 쓴다
  BRIDGE_DIR="$ROOT/sim/isaac_bridge"; SCENE_DIR="$ROOT"; ISAAC_ASSETS="$P3_ASSETS"
  cp "$ROS_WORK/robot_isaac.urdf" "$ISAAC_WORK/robot.urdf"
else
  log "Isaac 컨테이너에 장면 파일 복사"
  # (작성자 docker 모드, 미검증) 메시 경로를 Isaac 컨테이너 쪽 복사본으로
  docker exec "$ROSC" sed -i "s#[^\"]*/recycle_description/#$ISAAC_WORK/robot/recycle_description/#g" "$ROS_WORK/robot_isaac.urdf"
  tar -C "$ROOT/ros2/platform" -c recycle_description | isaac_untar robot
  # sim/assets: act_data 장면의 바닥 질감·제품 에셋 (빠지면 ActData 가 바닥 재질 0 개로 멈춤)
  tar -C "$ROOT" -c sim/isaac_bridge sim/assets sim/recycle_scene.py sim/p3_assets.py sim/objects.json sim/scenarios | isaac_untar .
  if grep -q '"world": *"project3"' "$SCENARIO_FILE"; then  # 발제 에셋 (USD·텍스처) 복사
    [ -d "$P3_ASSETS/usd" ] || die "발제 에셋 없음: $P3_ASSETS (sim/sim.env 의 P3_ASSETS)"
    tar -C "$P3_ASSETS" -c tools usd textures | isaac_untar assets
  fi
  ros_cat robot_isaac.urdf | docker exec -i "$ISAAC" bash -c "cat > $ISAAC_WORK/robot.urdf"
  BRIDGE_DIR="$ISAAC_WORK/sim/isaac_bridge"; SCENE_DIR="$ISAAC_WORK"; ISAAC_ASSETS="$ISAAC_WORK/assets"
fi
if grep -q '"world": *"project3"' "$SCENARIO_FILE"; then
  [ -d "$P3_ASSETS/usd" ] || die "발제 에셋 없음: $P3_ASSETS (sim/sim.env 의 P3_ASSETS)"
fi
if [ "$PICKTEST" = 0 ]; then
  python3 "$HERE/make_mission_params.py" "$SCENARIO_FILE" $([ "$VLM" = 1 ] || echo --no-vlm) $([ "$ACT" = 1 ] && echo --act) \
    | ros_put mission_sim.yaml
fi
tar -C "$HERE" -c pick_test.py p3_assets.py truth_log.py "scenarios/$SCENARIO.json" | ros_untar .
if [ "$SIM_MODE" = docker ] && [ -d "$P3_ASSETS/tools" ]; then  # p3_assets.py 가 읽는 에셋 상수·회차 (ROS 쪽)
  tar -C "$P3_ASSETS" -c tools/build_usd.py usd/rounds | ros_untar assets
fi
cp "$SCENARIO_FILE" "$RUN/scenario.json"
if [ "$ACT" = 1 ]; then  # ACT 집기 실행 파일·설정 (ROS 쪽 작업 폴더 act/ — tools/act_pick 은 그대로, 시뮬레이션 래퍼·설정은 sim/)
  tar -C "$ROOT" --exclude=__pycache__ --exclude=act_runs --exclude='*.log' -c tools/act_pick tools/analysis \
    sim/act_bridge sim/config sim/act_data/compress_relay.py | ros_untar act
  [ -z "${SIM_ACT_PARAMS:-}" ] || ros_put act/act_pick_extra.yaml < "$SIM_ACT_PARAMS"
  if [ "$PAPIMON_GATE" = 1 ]; then
    ros_put act/papimon_safety_gate.yaml < "$ROOT/tools/act_pick_pa22/cfg/safety_gate_pa22_stream_bypass.yaml"
  fi
fi

if [ "$VLM" = 1 ]; then
  curl -sf -m 3 "$OLLAMA_URL/api/tags" | grep -q "\"$VLM_MODEL\"" \
    || die "Ollama($OLLAMA_URL)에 $VLM_MODEL 없음 — 'ollama pull $VLM_MODEL' 또는 --no-vlm"
  curl -sf -m 3 "$OLLAMA_URL/api/tags" | grep -q "\"$SAY_MODEL\"" \
    || log "주의: Ollama 에 명령 해석 모델 $SAY_MODEL 없음 — 'ollama pull $SAY_MODEL' (또는 sim.env SAY_MODEL 비우기)"
fi
if [ "$ACT" = 1 ]; then  # --act: Ollama 는 명령 해석만 (CPU)
  curl -sf -m 3 "$OLLAMA_URL/api/tags" | grep -q "\"$SAY_MODEL\"" \
    || log "주의: Ollama 에 명령 해석 모델 $SAY_MODEL 없음 — sim/say.sh 가 해석 못 함 ('ollama pull $SAY_MODEL')"
fi

# ---------------------------------------------------------------- 실행
log "Isaac Sim 시작 ($([ "$GUI" = 1 ] && echo 창 || echo headless))"
[ "$GUI" = 1 ] && [ -z "${DISPLAY:-}" ] && die "--gui: DISPLAY 가 비어 있음 (데스크톱 세션의 터미널에서 실행)"
SCENE_CMD="cd $SCENE_DIR && $ISAAC_PY sim/recycle_scene.py $ISAAC_WORK/robot.urdf --isaac-bridge $BRIDGE_DIR \
  --scenario sim/scenarios/$SCENARIO.json --assets $ISAAC_ASSETS --output $ISAAC_WORK/out $([ "$GUI" = 1 ] || echo --headless) \
  > $ISAAC_WORK/out/scene.log 2>&1"
if [ "$SIM_MODE" = native ]; then
  setsid bash -c "$ENV_ISAAC; $SCENE_CMD" < /dev/null > /dev/null 2>&1 &
  echo "$!" >> "$ISAAC_PGIDS"
else
  XAUTH_ENV=()
  if [ "$GUI" = 1 ]; then
    # 창을 띄우려면 지금 X 세션의 인증 쿠키가 필요하다. 컨테이너를 만들 때 넣은 XAUTHORITY 파일은 로그아웃·재부팅 뒤
    # 사라져 창이 안 떴다 → 실행할 때마다 현재 쿠키로 파일을 만들어 넣는다 (호스트 이름 무관 ffff 형식).
    command -v xauth >/dev/null || die "--gui: 호스트에 xauth 필요 (sudo apt install xauth)"
    xa="$(mktemp)"
    xauth nlist "$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f "$xa" nmerge - 2>/dev/null
    docker cp "$xa" "$ISAAC:$ISAAC_WORK/.xauth" >/dev/null && rm -f "$xa"
    XAUTH_ENV=(-e XAUTHORITY=$ISAAC_WORK/.xauth)
  fi
  docker_bg "$ISAAC" "$ISAAC_PGIDS" "$ENV_ISAAC; $SCENE_CMD" -e DISPLAY="${DISPLAY:-}" "${XAUTH_ENV[@]}" > /dev/null \
    || die "Isaac 컨테이너에서 장면 시작 실패"
fi
for _ in $(seq 1 300); do
  isaac_has '준비 완료' out/scene.log && break
  isaac_has 'Traceback' out/scene.log && die "Isaac 장면 오류 (scene.log)"
  sleep 2
done
isaac_has '준비 완료' out/scene.log || die "Isaac 장면이 10분 안에 준비되지 않음"
log "Isaac 준비 완료"

start_robot() {  # pitch
  ros_bg robot "ros2 launch recycle_bringup robot.launch.py mode:=isaac camera_mount_rpy:='0 $1 0' \
    require_heartbeat:=$([ "$PICKTEST" = 1 ] && echo false || echo true) \
    safety_stream:=$([ "${SAFETY_STREAM:-0}" = 1 ] && echo true || echo false) \
    ${SIM_SAFETY_PARAMS:+safety_params:=$SIM_SAFETY_PARAMS} $([ "$ACT" = 1 ] && echo manual_grasp:=true)"
  for _ in $(seq 1 90); do ros_has '팔 모델 준비' robot.log && break; sleep 2; done
}
# 팔 HOME (Gate·컨트롤러가 막 떠서 처음 요청이 거부될 수 있음 → 재시도). 성공하면 0
# 미션 실행 때 Gate 는 heartbeat 필수라, 준비 단계 동안은 이 스크립트가 heartbeat 를 보낸다 (미션이 뜨면 미션이 보냄)
arm_home() {
  ros_bg heartbeat "timeout 120 ros2 topic pub -r 10 /safety/heartbeat std_msgs/msg/Empty '{}'"
  sleep 2
  local ok=1
  for _ in 1 2 3 4 5; do
    if ros_sh "timeout 90 ros2 action send_goal /arm_task \
        recycle_interfaces/action/ArmTask '{task: home}'" 2>&1 | grep -q 'SUCCEEDED'; then ok=0; break; fi
    sleep 5
  done
  if [ "$SIM_MODE" = native ]; then kill -INT -- "-$BGPID_heartbeat" 2>/dev/null || true
  else docker exec "$ROSC" bash -c 'kill -INT -- "-$1"' _ "$BGPID_heartbeat" 2>/dev/null || true; fi
  return $ok
}
# 카메라 pitch 보정: Isaac 에서 차체 기울기는 팔 자세에 따라 달라진다 (팔을 앞으로 뻗은 시작 자세 ≈ 8.5° 숙임,
# 접은 HOME ≈ 0°). 인식은 팔을 접은 상태에서 하므로, HOME 후의 실제 차체 자세로 정한다.
# SIM_CAMERA_PITCH=auto (기본) 면 측정, 숫자면 그 값 [rad, + = 앞으로 숙임].
measure_pitch() {
  ros_sh "timeout 20 python3 -c \"
import math, rclpy
from geometry_msgs.msg import PoseStamped
rclpy.init(); n = rclpy.create_node('pitch_probe'); box = []
n.create_subscription(PoseStamped, '/sim/ground_truth/base', box.append, 10)
while len(box) < 5: rclpy.spin_once(n, timeout_sec=0.1)
q = box[-1].pose.orientation
print('%.4f' % math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))
\"" 2>/dev/null | tail -1
}
if [ "${SIM_CAMERA_PITCH:-auto}" = auto ]; then
  start_robot 0
  arm_home || die "팔 HOME 실패 (robot.log) — 기울기를 잴 수 없음"
  sleep 6  # 팔을 접은 뒤 차체 흔들림이 가라앉을 때까지
  SIM_CAMERA_PITCH=$(measure_pitch)
  [ -n "$SIM_CAMERA_PITCH" ] || die "실제 차체 자세(/sim/ground_truth/base)를 받지 못함"
  log "팔 HOME 후 차체 기울기 $SIM_CAMERA_PITCH rad"
  if python3 -c "import sys; sys.exit(0 if abs($SIM_CAMERA_PITCH) > 0.02 else 1)"; then
    log "기울기가 커서 카메라 pitch 보정을 넣고 로봇 스택을 다시 띄움"
    stop_ros
    start_robot "$SIM_CAMERA_PITCH"
    arm_home || die "팔 HOME 실패 (robot.log)"  # 다시 띄우면 팔이 시작 자세(앞으로 뻗음)로 돌아간다
  fi
else
  start_robot "$SIM_CAMERA_PITCH"
  arm_home || log "팔 HOME 실패 (robot.log)"
  log "카메라 pitch 보정 $SIM_CAMERA_PITCH rad (sim.env 지정값)"
fi
if [ "$PICKTEST" = 1 ]; then
  log "팔 단독 파지 시험 ($SCENARIO, 시도 $TRIALS, 오프셋 $OFFSETS)"
  set +e
  ros_sh "cd $ROS_WORK && timeout $TIMEOUT python3 -u pick_test.py \
    --scenario scenarios/$SCENARIO.json --trials $TRIALS --offsets $OFFSETS --out pick_test.jsonl" | tee -a "$RUN/run.log"
  rc=${PIPESTATUS[0]}
  set -e
  exit "$rc"
fi
PROJECT3=0; grep -q '"world": *"project3"' "$SCENARIO_FILE" && PROJECT3=1
if [ "$PROJECT3" = 1 ]; then  # 발제 경기장: Nav2 (지도 = 에셋 좌표, 시작 0.55 0.55)
  ros_bg nav "ros2 launch recycle_bringup navigation.launch.py use_sim_time:=true"
  for _ in $(seq 1 60); do ros_has 'Managed nodes are active' nav.log && break; sleep 2; done
  ros_has 'Managed nodes are active' nav.log || die "Nav2 가 뜨지 않음 (nav.log)"
  sleep 10  # AMCL 초기 자세 (navigation.launch.py 가 8 s 뒤 발행)
  # AMCL 이 위치(/amcl_pose, map→odom)를 내기 시작했는지 확인. GUI 모드에서 첫 초기 자세를 받고도 위치를 안 내
  # Nav2 가 출발하지 못했다 → 안 나오면 초기 자세를 다시 보낸다
  amcl_ok=0
  for _ in $(seq 1 6); do
    if ros_sh "timeout 6 ros2 topic echo /amcl_pose --once --qos-durability transient_local --qos-reliability reliable" >/dev/null 2>&1; then
      amcl_ok=1; break
    fi
    log "AMCL 위치 없음 — 초기 자세 다시 보냄"
    ros_sh "ros2 topic pub --once -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
      '{header: {frame_id: map}, pose: {pose: {position: {x: 0.55, y: 0.55}, orientation: {w: 1.0}}, \
      covariance: [0.04,0,0,0,0,0, 0,0.04,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.03]}}'" >/dev/null 2>&1 || true
    sleep 3
  done
  [ "$amcl_ok" = 1 ] || die "AMCL 이 위치를 내지 않음 (nav.log)"
  log "Nav2 준비 완료"
fi
# --act: 탐지는 Lens-0 (act_pick_server_sim detect, 아래 ACT 블록), VLM(Ollama) 확인·선택 없음 → 인식 launch 를 띄우지 않는다
[ "$ACT" = 1 ] || ros_bg perception "ros2 launch recycle_perception perception.launch.py use_sim_time:=true \
  $([ "$PROJECT3" = 1 ] && echo 'detector:=region localizer:=false' || echo 'detector:=sim_color') \
  vlm:=$([ "$VLM" = 1 ] && echo true || echo false) vlm_compressed:=false vlm_enforce:=$([ "$ENFORCE" = 1 ] && echo true || echo false) \
  vlm_model:=$VLM_MODEL ollama_url:=$OLLAMA_URL vlm_log_dir:=$ROS_WORK"
# 실제 위치 기록 (차체·AMCL·물품, TRUTH_HZ — 기본 1 Hz) → truth.jsonl. summarize.py 가 AMCL 오차·물품이 움직인 시각을 뽑는다
ros_bg truth "python3 $ROS_WORK/truth_log.py $ROS_WORK/truth.jsonl --hz ${TRUTH_HZ:-1}"
[ "$RECORD" = 1 ] && ros_bg record "ros2 launch recycle_bringup record.launch.py output:=$ROS_WORK/bag images:=false depth:=false"
# 3 Master: control_master (주행·팔·VLA action 서버, 미션 쪽 /cmd_vel (+ control 이 보낸 Nav2 goal 의 collision_monitor 출력)·/safety/heartbeat 유일 발행자) 와 perception_master
# (관측·대상 선택·확인 action 서버) 를 mission_master 보다 먼저. 같은 파라미터 파일 (노드 이름 구역).
# 패키지: control_master = recycle_control_master, perception_master = recycle_perception_master, mission_master·mission.yaml = recycle_mission.
# mission_master 는 시작 검사에서 두 Master 의 서버·상태 (/control/status, vlm_select.* 설정) 를 기다린다
ros_bg control_master "ros2 run recycle_control_master control_master --ros-args \
  --params-file $ROS_WS/install/recycle_mission/share/recycle_mission/config/mission.yaml \
  --params-file $ROS_WORK/mission_sim.yaml -p use_sim_time:=true \
  -p use_vla_approach:=$([ "${VLA_APPROACH:-0}" = 1 ] && echo true || echo false)"
ros_bg perception_master "ros2 run recycle_perception_master perception_master --ros-args \
  --params-file $ROS_WS/install/recycle_mission/share/recycle_mission/config/mission.yaml \
  --params-file $ROS_WORK/mission_sim.yaml -p use_sim_time:=true"
ros_bg mission "ros2 run recycle_mission mission_master --ros-args \
  --params-file $ROS_WS/install/recycle_mission/share/recycle_mission/config/mission.yaml \
  --params-file $ROS_WORK/mission_sim.yaml -p use_sim_time:=true -p log_dir:=$ROS_WORK"

for _ in $(seq 1 90); do
  ros_has '검사 통과|검사를 건너뜀' mission.log && break
  ros_has '파라미터 오류' mission.log && die "미션 설정 오류 (mission.log)"
  ros_has '파라미터 오류' control_master.log && die "control_master 설정 오류 (control_master.log)"
  sleep 2
done
ros_has '검사 통과|검사를 건너뜀' mission.log || die "미션 노드가 준비되지 않음 (robot.log, mission.log)"
log "ROS 스택 준비 완료"

# ---------------------------------------------------------------- ACT 집기 (--act)
# arm_task_server(manual_grasp) 가 PICK 때 운반 자세로 그리퍼를 열고 /manipulation/handover_request=waiting →
# act_handover 가 /act_pick 호출 → act_pick_server_sim (시작 자세 → Lens-0 → 조준 → ACT → 닫기 → 운반 자세) → handover_done
if [ "$ACT" = 1 ]; then
  if [ "$SIM_MODE" = native ]; then  # ACT·Lens 를 act_pick_server 가 자식 프로세스로 (ACT_PY·LENS_PY)
    ACT_LOG="$ROS_WORK/act_runs"
    ACT_PY_ENV="source $ACT_ENV"
  else  # docker: 호스트 venv 를 TCP 로 중계 (컨테이너는 --network host). Lens 는 사진 경로로 받으므로 공유 폴더에 기록
    [ -n "${SIM_ACT_SHARE:-}" ] || die "--act (docker): SIM_ACT_SHARE=<호스트와 ROS 컨테이너가 같은 경로로 보는 폴더> 를 sim/sim.local.env 에"
    mkdir -p "$SIM_ACT_SHARE"
    probe="$SIM_ACT_SHARE/.probe_$$"; echo ok > "$probe"
    docker exec "$ROSC" test -f "$probe" || { rm -f "$probe"; die "--act: 컨테이너 $ROSC 에서 $SIM_ACT_SHARE 가 호스트와 같은 폴더가 아님"; }
    rm -f "$probe"
    ACT_SHARE_RUN="$SIM_ACT_SHARE/$(basename "$RUN")"; ACT_LOG="$ACT_SHARE_RUN"
    SIM_ACT_PORT="${SIM_ACT_PORT:-5611}" SIM_LENS_PORT="${SIM_LENS_PORT:-5612}"
    for p in "$SIM_ACT_PORT" "$SIM_LENS_PORT"; do
      python3 -c "import socket, sys; s = socket.socket(); s.bind(('127.0.0.1', int(sys.argv[1])))" "$p" 2>/dev/null \
        || die "--act: 포트 $p 이미 사용 중 (SIM_ACT_PORT·SIM_LENS_PORT 로 바꾸기)"
    done
    # 붙을 때 띄우고 끊기면 끄는 서버 (--per-client): act_pick_server 가 끝나면 Lens-0·ACT 도 GPU 에서 내려간다
    ACT_BRIDGE_PGIDS="$RUN/act_bridge.pgids"
    (
      source "$ACT_ENV"
      setsid python3 -u "$HERE/act_bridge/tcp_serve.py" "$SIM_ACT_PORT" --per-client -- \
        "$ACT_PY" "$ROOT/tools/act_pick/act_server.py" --ckpt "$ACT_CKPT_USE" > "$RUN/act_bridge_act.log" 2>&1 < /dev/null &
      echo $! >> "$ACT_BRIDGE_PGIDS"
      setsid python3 -u "$HERE/act_bridge/tcp_serve.py" "$SIM_LENS_PORT" --per-client -- \
        "$LENS_PY" -B "$ROOT/tools/act_pick/lens_server.py" > "$RUN/act_bridge_lens.log" 2>&1 < /dev/null &
      echo $! >> "$ACT_BRIDGE_PGIDS"
    )
    for _ in $(seq 1 20); do
      grep -q listening "$RUN/act_bridge_act.log" 2>/dev/null && grep -q listening "$RUN/act_bridge_lens.log" 2>/dev/null && break
      sleep 0.5
    done
    ACT_PY_ENV="export ACT_PY=$ROS_WORK/act/sim/act_bridge/act_py.sh LENS_PY=$ROS_WORK/act/sim/act_bridge/lens_py.sh \
SIM_ACT_PORT=$SIM_ACT_PORT SIM_LENS_PORT=$SIM_LENS_PORT"
  fi
  ros_bg relay "python3 -u $ROS_WORK/act/sim/act_data/compress_relay.py"  # act_pick_server 는 압축 영상을 받는다
  ros_bg act_pick "$ACT_PY_ENV; export OLLAMA_URL=$OLLAMA_URL; cd $ROS_WORK/act && \
    python3 -u sim/act_bridge/act_pick_server_sim.py --ros-args --params-file sim/config/act_pick_sim.yaml \
    ${SIM_ACT_PARAMS:+--params-file act_pick_extra.yaml} -p use_sim_time:=true -p ckpt:=$ACT_CKPT_USE -p log_dir:=$ACT_LOG"
  for _ in $(seq 1 90); do
    ros_has '준비: /act_pick' act_pick.log && break
    ros_has 'Traceback|RuntimeError' act_pick.log && die "act_pick_server 오류 (act_pick.log)"
    sleep 2
  done
  ros_has '준비: /act_pick' act_pick.log || die "act_pick_server 가 3 분 안에 준비되지 않음 (act_pick.log)"
  ros_bg act_handover "python3 -u $ROS_WORK/act/tools/act_pick/act_handover.py --log $ROS_WORK/act_handover.jsonl"
  for _ in $(seq 1 30); do ros_has 'ACT 집기 대기' act_handover.log && break; sleep 1; done
  ros_has 'ACT 집기 대기' act_handover.log || die "act_handover 가 뜨지 않음 (act_handover.log)"
  echo "$RUN" > "$ACT_MARK"
  log "ACT 집기 준비 (Gate $SIM_SAFETY_PARAMS, 체크포인트 $ACT_CKPT_USE, 기록 $ACT_LOG) GPU $(nvidia-smi \
--query-gpu=memory.used,memory.total --format=csv,noheader 2>/dev/null || echo ?)"
fi

if [ "$MISSION" = 0 ]; then
  log "--no-mission: 직접 시험하세요. 예) 다른 터미널에서 sim/console.sh 와 같은 ROS 환경으로 ros2 service call /mission/start std_srvs/srv/Trigger"
  log "Ctrl-C 로 정리합니다."
  while true; do sleep 5; done
fi

sleep 3
ros_sh "ros2 service call /mission/start std_srvs/srv/Trigger" >> "$RUN/run.log" 2>&1
log "미션 시작 (최대 ${TIMEOUT}s)"
start=$(date +%s) seen=0
while :; do
  lines="$(ros_cat mission.log | grep -E ' → |VLM 판단' || true)"
  total=$(printf '%s\n' "$lines" | grep -c . || true)
  if [ "$total" -gt "$seen" ]; then
    printf '%s\n' "$lines" | tail -n +"$((seen + 1))" | sed -E 's/^\[[A-Z]+\] \[[0-9.]+\] \[mission_master\]: /  /' | tee -a "$RUN/run.log"
    seen=$total
  fi
  printf '%s\n' "$lines" | grep -qE '→ (COMPLETE|ERROR|IDLE)' && break  # 미션 3계층: 회차 끝 (보류 포함·복구 실패·VLM 불일치 정지)
  [ $(( $(date +%s) - start )) -gt "$TIMEOUT" ] && { log "시간 초과"; break; }
  sleep 5
done

# ---------------------------------------------------------------- 요약 (실제 위치로 판정)
ros_sh "timeout 10 ros2 topic echo /sim/ground_truth/objects std_msgs/msg/String --field data --once" \
  > "$RUN/final_objects.txt" 2>/dev/null || true
# 자세 (발제 물품은 원점이 밑면 중심이라 누우면 한쪽 끝 → summarize.py 가 중심을 구함)
ros_sh "timeout 10 ros2 topic echo /sim/ground_truth/object_poses std_msgs/msg/String --field data --once" \
  > "$RUN/final_object_poses.txt" 2>/dev/null || true
collect_logs
python3 "$HERE/summarize.py" "$RUN" | tee "$RUN/summary.txt"
grep -q '^결과: 전부 성공' "$RUN/summary.txt"
