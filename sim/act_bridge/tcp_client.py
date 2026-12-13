#!/usr/bin/env python3
"""컨테이너 쪽 중계: venv 파이썬 대신 불린다. act_runner 가 <ACT_PY> act_server.py ... 로 부르면 인자는 무시하고
표준 입출력을 호스트 tcp_serve.py (포트 = 환경 변수 BRIDGE_PORT, 없으면 argv[1]) 로 이어 준다.
이 프로세스가 끝나면 (act_runner.Server.close) 연결이 끊기고, --per-client 호스트 서버는 그 서버를 끈다."""
import os
import socket
import sys
import threading

port = int(os.environ.get("BRIDGE_PORT", "0")) or int(sys.argv[1])
s = socket.create_connection(("127.0.0.1", port))
f = s.makefile("rw", encoding="utf-8", newline="\n")


def pump_in():
    for line in sys.stdin:
        f.write(line)
        f.flush()
    s.shutdown(socket.SHUT_WR)


threading.Thread(target=pump_in, daemon=True).start()
for line in f:
    sys.stdout.write(line)
    sys.stdout.flush()
