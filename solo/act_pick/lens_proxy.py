#!/usr/bin/env python3
"""LENS_PY 자리에 넣는 중계: Lens 를 새로 올리지 않고 act_pick_server 가 띄운 것 하나를 빌려 쓴다 (GPU 8 GB).
stdin 의 JSON 한 줄 → unix socket → 답 한 줄. act_runner 가 넘기는 인자(-B lens_server.py)는 무시한다."""
import os
import socket
import sys

sock = socket.socket(socket.AF_UNIX)
sock.connect(os.environ.get("LENS_SOCK", "/tmp/lv3_lens.sock"))
replies = sock.makefile("r")
print('{"ready":true}', flush=True)
for line in sys.stdin:
    sock.sendall(line.encode())
    out = replies.readline()
    if not out:
        break
    print(out, end="", flush=True)
