#!/usr/bin/env python3
"""Bridge team mission handover requests (/manipulation/handover_request) to pa22 pick.sh / pickd."""

import argparse
import json
import os
from pathlib import Path
import subprocess
from threading import Lock, Thread
import time

HERE = Path(__file__).resolve().parent
DEFAULT_PICK_SCRIPT = HERE / "pick.sh"
KOREAN = {"can": "캔", "pet": "페트병", "carton": "종이팩"}
DEFAULT_PICK_ARGS = (
    "--speed", "1.0",
    "--vmax", "0.55",
    "--lock-j1",
    "--aim-geom",
    "--virtual-j1", "-2.36",
    "--max-cycles", "30",
)
EXIT_LABELS = {
    0: (True, "holding"),
    1: (False, "hold"),
    2: (False, "empty"),
    3: (False, "target_absent"),
    4: (False, "target_far"),
}


def build_pick_command(cls, pick_script=DEFAULT_PICK_SCRIPT, extra_args=DEFAULT_PICK_ARGS):
    if cls not in KOREAN:
        raise ValueError(f"Unsupported class: {cls!r}")
    return [str(pick_script), f"{KOREAN[cls]}을 집어", *[str(a) for a in extra_args]]


def interpret_exit_code(code):
    code = int(code)
    return EXIT_LABELS.get(code, (False, f"error_{code}"))


class SubprocessHandle:
    """Manage one running pick.sh subprocess and notify completion on exit."""

    def __init__(self, cmd, on_complete):
        # 12-09: 집기 출력 (보류 이유 등) 을 파일로도 남긴다 (탭 화면에만 있어 원인을 못 봤다)
        log = os.path.expanduser(time.strftime("~/lv3_runs/pick_handover/pick_%H%M%S.log"))
        self._log_f = open(log, "w")
        self._proc = subprocess.Popen(cmd, text=True, stdout=self._log_f, stderr=subprocess.STDOUT)
        self._cancelled = False

        def wait_loop():
            rc = self._proc.wait()
            if not self._cancelled:
                on_complete(rc)

        Thread(target=wait_loop, daemon=True).start()

    def cancel(self):
        self._cancelled = True
        if self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self._proc.kill()


class HandoverBridge:
    """Pure state machine for /manipulation/handover_request -> pick.sh -> /manipulation/handover_done."""

    def __init__(
        self,
        *,
        launch_fn,
        done_pub,
        stop_pub,
        pick_script=DEFAULT_PICK_SCRIPT,
        extra_args=DEFAULT_PICK_ARGS,
        human_fallback=False,
        log_path=None,
        clock=time.monotonic,
        wall_clock=time.time,
    ):
        self.launch_fn = launch_fn
        self.done_pub = done_pub
        self.stop_pub = stop_pub
        self.pick_script = pick_script
        self.extra_args = tuple(extra_args)
        self.human_fallback = human_fallback
        self.clock = clock
        self.wall_clock = wall_clock

        self._lock = Lock()
        self.target = ""
        self.run_id = ""
        self.state = "idle"
        self.wait_target_until = None
        self._t_req = 0.0
        self._active_handle = None
        self._active_token = 0
        self._next_token = 0

        self._log_file = None
        if log_path is not None:
            path = Path(log_path).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            self._log_file = path.open("a", encoding="utf-8")

    def _log(self, **kw):
        if self._log_file is None:
            return
        entry = {"t": round(self.wall_clock(), 3), "run_id": self.run_id, "target": self.target, **kw}
        self._log_file.write(json.dumps(entry, ensure_ascii=False) + "\n")
        self._log_file.flush()

    def close(self):
        handle = None
        with self._lock:
            handle = self._active_handle
            self._active_handle = None
            self._active_token = 0
        if handle is not None:
            handle.cancel()
            self.stop_pub()
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None

    def on_status(self, target_class, run_id=""):
        with self._lock:
            self.target = target_class or ""
            self.run_id = run_id or ""

    def on_request(self, state):
        cancel_handle = None
        should_start = False
        with self._lock:
            prev, self.state = self.state, state
            if state == "waiting" and prev != "waiting":
                should_start = True
            elif state != "waiting" and self._active_handle is not None:
                cancel_handle = self._active_handle
                self._active_handle = None
                self._active_token = 0
                self.wait_target_until = None
                self._log(event="cancel_by_mission")
        if cancel_handle is not None:
            cancel_handle.cancel()
            self.stop_pub()
        if should_start:
            self._start(retry=False)

    def tick(self, now=None):
        should_start = False
        with self._lock:
            if self.wait_target_until is None:
                return
            current = self.clock() if now is None else now
            if self.state != "waiting":
                self.wait_target_until = None
            elif self.target in KOREAN or current >= self.wait_target_until:
                self.wait_target_until = None
                should_start = True
        if should_start:
            self._start(retry=True)

    def _start(self, *, retry):
        with self._lock:
            cls = self.target
            if not retry:
                self._t_req = self.clock()
            if cls not in KOREAN:
                if not retry:
                    self.wait_target_until = self.clock() + 5.0
                    self._log(event="wait_target", cls=cls)
                    return
                self._log(event="no_target", cls=cls)
                self._answer_locked(False, "no_target")
                return
            if self._active_handle is not None:
                return
            cmd = build_pick_command(cls, self.pick_script, self.extra_args)
            self._next_token += 1
            token = self._next_token
            self._active_token = token
            self._log(event="start", cls=cls, cmd=cmd)

        handle = self.launch_fn(cmd, lambda rc, tok=token: self._on_complete(tok, rc))
        with self._lock:
            if self._active_token != token or self.state != "waiting":
                self._active_token = 0
                cancel_late = handle
            else:
                self._active_handle = handle
                cancel_late = None
        if cancel_late is not None:
            cancel_late.cancel()
            self.stop_pub()

    def _on_complete(self, token, returncode):
        ok, label = interpret_exit_code(returncode)
        with self._lock:
            if token != self._active_token:
                return
            self._active_handle = None
            self._active_token = 0
            elapsed = round(self.clock() - self._t_req, 2)
            self._log(event="result", returncode=int(returncode), ok=ok, label=label, seconds=elapsed)
            if self.state != "waiting":
                return
            if ok or not self.human_fallback:
                self._answer_locked(ok, label)
            else:
                self._log(event="human_fallback", label=label)

    def _answer_locked(self, ok, why):
        self._log(event="answer", ok=bool(ok), why=why)
        self.done_pub(bool(ok))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pick-script", type=Path, default=DEFAULT_PICK_SCRIPT)
    ap.add_argument("--human-fallback", action="store_true",
                    help="if pick fails, leave handover_done unpublished so human handover.py can answer")
    ap.add_argument("--log", default=os.path.expanduser(time.strftime("~/lv3_runs/pick_handover/%Y%m%d-%H%M%S.jsonl")))
    ap.add_argument("--extra-args", nargs=argparse.REMAINDER, default=list(DEFAULT_PICK_ARGS))
    args = ap.parse_args(argv)

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, Empty, String
    from recycle_interfaces.msg import MissionStatus

    rclpy.init()
    node = Node("pick_handover")
    latched = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    done_pub = node.create_publisher(Bool, "/manipulation/handover_done", 5)
    stop_pub = node.create_publisher(Empty, "/pick/stop", 5)
    bridge = HandoverBridge(
        launch_fn=SubprocessHandle,
        done_pub=lambda ok: done_pub.publish(Bool(data=bool(ok))),
        stop_pub=lambda: stop_pub.publish(Empty()),
        pick_script=args.pick_script,
        extra_args=args.extra_args,
        human_fallback=args.human_fallback,
        log_path=args.log,
    )
    node.create_subscription(String, "/manipulation/handover_request",
                             lambda msg: bridge.on_request(msg.data), latched)
    node.create_subscription(MissionStatus, "/mission/status",
                             lambda msg: bridge.on_status(msg.target_class, msg.run_id), 10)
    node.create_timer(0.2, bridge.tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        bridge.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
