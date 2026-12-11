#!/usr/bin/env python3
"""Keep ACT and Lens-0 loaded and run one pick request at a time."""

from contextlib import redirect_stderr, redirect_stdout
import errno
import json
import os
from pathlib import Path
from queue import Empty, Queue
import signal
import socket
import stat
import sys
from threading import Event, Lock, Thread
import time

DEFAULT_CKPT = os.environ.get("PICK_CKPT", os.path.expanduser("~/waffle_ex/act_test/runs/real_v5/checkpoints/030000/pretrained_model"))
SOCKET_PATH = Path(f"/tmp/pickd-{os.getuid()}.sock")


class Shutdown(BaseException):
    pass


def stop_on_signal(signum, frame):
    raise Shutdown


def send(conn, text):
    try:
        conn.sendall(text.encode("utf-8", errors="replace"))
    except OSError:
        return False
    return True


class Output:
    def __init__(self, conn):
        self.conn = conn
        self.pending = ""
        self.connected = True

    def write(self, text):
        complete, newline, self.pending = (self.pending + text).rpartition("\n")
        if newline and self.connected:
            self.connected = send(self.conn, complete + newline)
        return len(text)

    def flush(self):
        pass  # Keep partial lines together across calls to print.

    def end(self):
        if self.pending:
            self.write("\n")


def finish(conn, code):
    send(conn, json.dumps({"pickd_exit": code}) + "\n")


def bind(listener, path):
    try:
        listener.bind(str(path))
    except OSError as exc:
        if exc.errno != errno.EADDRINUSE:
            raise
        entry = path.lstat()
        if not stat.S_ISSOCK(entry.st_mode) or entry.st_uid != os.getuid():
            raise
        with socket.socket(socket.AF_UNIX) as probe:
            probe.settimeout(1)
            try:
                probe.connect(str(path))
            except ConnectionRefusedError:
                if path.lstat() != entry:
                    raise
                path.unlink()
                listener.bind(str(path))
            else:
                raise RuntimeError(f"pickd already listening at {path}")


class PickDaemon:
    def __init__(self, ckpt, runner=None, server_factory=None):
        import act_runner

        self.runner = act_runner.main if runner is None else runner
        self.server_factory = act_runner.Server if server_factory is None else server_factory
        self.start_act = act_runner.start_act_server
        self.start_lens = act_runner.start_lens_server
        self.servers = {"act": None, "lens": None, "act_ckpt": ckpt}
        self.active = Lock()
        self.requests = Queue()
        self.stopping = Event()

    def start_server(self, kind):
        started = time.monotonic()
        if kind == "act":
            server = self.start_act(self.servers["act_ckpt"], self.server_factory)
        else:
            server = self.start_lens(self.server_factory)
        self.servers[kind] = server
        return time.monotonic() - started

    def recover_servers(self):
        for kind in ("act", "lens"):
            server = self.servers[kind]
            if server is not None and server.alive:
                continue
            if server is not None:
                server.close()
                self.servers[kind] = None
            print(f"restarting {kind} server ...")
            self.start_server(kind)

    def accept_requests(self, listener):
        while not self.stopping.is_set():
            try:
                conn, _ = listener.accept()
            except TimeoutError:
                continue
            conn.settimeout(2)
            if self.active.acquire(blocking=False):
                self.requests.put(conn)
            else:
                with conn:
                    send(conn, "busy\n")
                    finish(conn, 1)

    def run_request(self, conn):
        output = Output(conn)
        code = 1
        with redirect_stdout(output), redirect_stderr(output):
            try:
                with conn.makefile("rb") as request:
                    line = request.readline(1024 * 1024)
                data = json.loads(line)
                if isinstance(data, dict) and data.get("health") is True:
                    ready = all(self.servers[k] is not None and self.servers[k].alive
                                for k in ("act", "lens"))
                    send(conn, json.dumps({"pickd_ready": ready}) + "\n")
                    return 0 if ready else 1
                argv = data.get("argv") if isinstance(data, dict) else None
                if not line.endswith(b"\n") or not isinstance(argv, list) or not all(
                    isinstance(arg, str) for arg in argv
                ):
                    raise ValueError('expected one JSON line with an "argv" list of strings')
                self.recover_servers()
                code = self.runner(argv, self.servers) or 0
            except SystemExit as exc:
                code = exc.code if isinstance(exc.code, int) else int(exc.code is not None)
                if exc.code is not None and (code or not isinstance(exc.code, int)):
                    print(f"SystemExit: {exc.code}")
            except Exception as exc:
                print(f"{type(exc).__name__}: {exc}")
            finally:
                output.end()
        return code

    def run(self, listener):
        acceptor = None
        try:
            act_time = self.start_server("act")
            lens_time = self.start_server("lens")
            print(f"pickd ready (act {act_time:.2f} s, lens {lens_time:.2f} s)", flush=True)
            acceptor = Thread(target=self.accept_requests, args=(listener,))
            acceptor.start()
            while not self.stopping.is_set():
                try:
                    conn = self.requests.get(timeout=0.2)
                except Empty:
                    continue
                with conn:
                    try:
                        code = self.run_request(conn)
                    finally:
                        self.active.release()
                    finish(conn, code)
        finally:
            self.stopping.set()
            if acceptor is not None:
                acceptor.join()
            while not self.requests.empty():
                self.requests.get_nowait().close()
            try:
                if self.servers["lens"] is not None:
                    self.servers["lens"].close()
            finally:
                if self.servers["act"] is not None:
                    self.servers["act"].close()

    def serve(self, path):
        with socket.socket(socket.AF_UNIX) as listener:
            bind(listener, path)
            try:
                path.chmod(0o600)
                listener.listen()
                listener.settimeout(0.2)
                self.run(listener)
            finally:
                path.unlink(missing_ok=True)


def client(path, runner_path, argv):
    with socket.socket(socket.AF_UNIX) as conn:
        try:
            conn.connect(str(path))
        except OSError:
            os.execv(sys.executable, [sys.executable, runner_path, *argv])
        try:
            conn.sendall((json.dumps({"argv": argv}) + "\n").encode("utf-8"))
        except BrokenPipeError:
            pass  # A busy daemon may reply and close before the request is sent.
        try:
            with conn.makefile("rb") as replies:
                for line in replies:
                    if line.startswith(b'{"pickd_exit": '):
                        try:
                            result = json.loads(line)
                        except ValueError:
                            result = {}
                        if isinstance(result, dict) and result.keys() == {"pickd_exit"}:
                            if type(result["pickd_exit"]) is int:
                                return result["pickd_exit"]
                    sys.stdout.buffer.write(line)
                    sys.stdout.buffer.flush()
        except OSError as exc:
            print(f"pickd: {exc}", file=sys.stderr)
            return 1
    print("pickd: connection closed before exit status", file=sys.stderr)
    return 1


def main():
    # A terminal may be reopened while its daemon is still running. Reuse
    # only a server which answers the health protocol, not a stale socket.
    if len(sys.argv) == 1:
        try:
            with socket.socket(socket.AF_UNIX) as probe:
                probe.settimeout(2)
                probe.connect(str(SOCKET_PATH))
                probe.sendall(b'{"health":true}\n')
                reply = json.loads(probe.makefile("rb").readline(4096))
                if reply.get("pickd_ready") is True:
                    print(f"pickd already ready; reusing {SOCKET_PATH}", flush=True)
                    return 0
        except (OSError, ValueError, AttributeError):
            pass
    if len(sys.argv) > 1 and sys.argv[1] == "--client":
        return client(SOCKET_PATH, sys.argv[2], sys.argv[3:])
    signal.signal(signal.SIGTERM, stop_on_signal)
    try:
        PickDaemon(os.environ.get("PICK_CKPT") or DEFAULT_CKPT).serve(SOCKET_PATH)
    except Shutdown:
        return 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
