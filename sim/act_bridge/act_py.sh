#!/bin/sh
# 컨테이너 쪽 ACT_PY 대신: act_runner.Server 가 "<ACT_PY> act_server.py ..." 로 부르면 인자는 무시하고
# 호스트 tcp_serve.py (포트 SIM_ACT_PORT, 기본 5601) 에 붙는다. sim/act_data/README.md "호스트↔컨테이너 중계"
exec env BRIDGE_PORT="${SIM_ACT_PORT:-5601}" python3 "$(dirname "$0")/tcp_client.py"
