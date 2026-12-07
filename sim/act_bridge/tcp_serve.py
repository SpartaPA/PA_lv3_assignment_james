#!/usr/bin/env python3
"""호스트 쪽 중계: JSON 줄 서버(act_server.py · lens_server.py)를 띄워 TCP 로 한 번에 클라이언트 하나에 제공한다.
호스트에 ROS 가 없고 ROS 가 컨테이너에 있는 PC 용 (컨테이너는 같은 주소 127.0.0.1 — --network host).
서버가 처음 찍은 줄({"ready": ...})을 클라이언트마다 다시 보내 act_runner.Server() 가 그대로 동작한다.

  tcp_serve.py <포트> -- <서버 명령...>               # 서버를 한 번 띄워 두고 계속 씀 (sim/act_bridge/start_servers.sh)
  tcp_serve.py <포트> --per-client -- <서버 명령...>  # 클라이언트가 붙을 때 띄우고 끊기면 끔 (sim/run.sh --act:
                                                      #   Lens-0 는 집을 때만 GPU 에 올림, sim/act_data/README.md "GPU")
"""
import signal
import socket
import subprocess
import sys

port = int(sys.argv[1])
per_client = "--per-client" in sys.argv[2:sys.argv.index("--")]
cmd = sys.argv[sys.argv.index("--") + 1:]


def start():
    """서버를 띄우고 첫 JSON 줄(ready)까지 읽는다. (프로세스, ready 줄)"""
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    ready = p.stdout.readline()
    while ready and not ready.lstrip().startswith("{"):
        ready = p.stdout.readline()
    if not ready:
        p.wait()
        sys.exit(f"server died: {cmd}")
    print(f"[tcp_serve {port}] ready: {ready.strip()}", flush=True)
    return p, ready


def stop(p):
    if p.poll() is None:
        p.terminate()
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
    print(f"[tcp_serve {port}] server stopped (rc {p.returncode})", flush=True)


# 백그라운드로 띄우면 SIGINT 가 무시된 채 시작한다 → INT·TERM 모두 정상 종료로 (finally 에서 서버도 끔)
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
p, ready = (None, None) if per_client else start()
s = socket.socket()
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("127.0.0.1", port))
s.listen(1)
print(f"[tcp_serve {port}] listening ({'per-client' if per_client else 'persistent'})", flush=True)
try:
    while per_client or p.poll() is None:
        conn, _ = s.accept()
        f = conn.makefile("rw", encoding="utf-8", newline="\n")
        try:
            if per_client:
                print(f"[tcp_serve {port}] client connected → starting server", flush=True)
                p, ready = start()
            f.write(ready)
            f.flush()
            for line in f:
                p.stdin.write(line)
                p.stdin.flush()
                out = p.stdout.readline()
                while out and not out.lstrip().startswith("{"):
                    out = p.stdout.readline()
                f.write(out)
                f.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            conn.close()
            if per_client and p is not None:
                print(f"[tcp_serve {port}] client gone", flush=True)
                stop(p)
                p = None
finally:
    if p is not None:
        stop(p)
