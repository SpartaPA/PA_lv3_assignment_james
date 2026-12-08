#!/bin/sh
# 컨테이너 쪽 LENS_PY 대신: 호스트 tcp_serve.py (포트 SIM_LENS_PORT, 기본 5602) 에 붙는다 (act_py.sh 와 같음)
exec env BRIDGE_PORT="${SIM_LENS_PORT:-5602}" python3 "$(dirname "$0")/tcp_client.py"
