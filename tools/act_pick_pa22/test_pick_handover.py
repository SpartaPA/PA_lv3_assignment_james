"""CPU-only tests for pick_handover mission bridge."""

import json
from pathlib import Path

import pytest

from pick_handover import (
    DEFAULT_PICK_ARGS,
    HandoverBridge,
    build_pick_command,
    interpret_exit_code,
)


def test_build_pick_command_and_exit_codes():
    assert build_pick_command("can", Path("/x/pick.sh")) == ["/x/pick.sh", "캔을 집어", *DEFAULT_PICK_ARGS]
    assert build_pick_command("pet", Path("/x/pick.sh"), ()) == ["/x/pick.sh", "페트병을 집어"]
    assert build_pick_command("carton", Path("/x/pick.sh"), ()) == ["/x/pick.sh", "종이팩을 집어"]
    with pytest.raises(ValueError):
        build_pick_command("other", Path("/x/pick.sh"))

    assert interpret_exit_code(0) == (True, "holding")
    assert interpret_exit_code(1) == (False, "hold")
    assert interpret_exit_code(2) == (False, "empty")
    assert interpret_exit_code(3) == (False, "target_absent")
    assert interpret_exit_code(4) == (False, "target_far")
    assert interpret_exit_code(99) == (False, "error_99")


def _make_bridge(tmp_path, *, human_fallback=False):
    now = [100.0]
    launched = []
    done = []
    stops = []

    class FakeHandle:
        def __init__(self, cmd, cb):
            self.cmd = cmd
            self.cb = cb
            self.cancelled = False

        def cancel(self):
            self.cancelled = True

    def launch(cmd, cb):
        handle = FakeHandle(cmd, cb)
        launched.append(handle)
        return handle

    log_path = tmp_path / "handover.jsonl"
    bridge = HandoverBridge(
        launch_fn=launch,
        done_pub=done.append,
        stop_pub=lambda: stops.append(now[0]),
        pick_script=Path("/tmp/pick.sh"),
        human_fallback=human_fallback,
        log_path=log_path,
        clock=lambda: now[0],
        wall_clock=lambda: now[0],
    )
    return bridge, now, launched, done, stops, log_path


def test_waiting_can_success_publishes_done_true(tmp_path):
    bridge, _, launched, done, stops, log_path = _make_bridge(tmp_path)
    bridge.on_status("can", "run1")
    bridge.on_request("waiting")
    assert len(launched) == 1
    assert launched[0].cmd[:2] == ["/tmp/pick.sh", "캔을 집어"]
    launched[0].cb(0)
    assert done == [True]
    assert stops == []
    bridge.close()
    events = [json.loads(line)["event"] for line in log_path.read_text().splitlines()]
    assert events == ["start", "result", "answer"]


@pytest.mark.parametrize(("human_fallback", "expected_done"), [(False, [False]), (True, [])])
def test_empty_grasp_respects_human_fallback(tmp_path, human_fallback, expected_done):
    bridge, _, launched, done, _, _ = _make_bridge(tmp_path, human_fallback=human_fallback)
    bridge.on_status("pet", "run2")
    bridge.on_request("waiting")
    launched[0].cb(2)
    assert done == expected_done
    bridge.close()


def test_target_class_late_arrival_and_timeout(tmp_path):
    bridge, now, launched, done, _, _ = _make_bridge(tmp_path)
    bridge.on_request("waiting")
    assert launched == []
    now[0] += 1.0
    bridge.on_status("carton", "run3")
    bridge.tick()
    assert len(launched) == 1
    assert launched[0].cmd[1] == "종이팩을 집어"
    launched[0].cb(0)
    assert done == [True]

    # Timeout case when target_class stays unknown for 5 s
    bridge2, now2, launched2, done2, _, _ = _make_bridge(tmp_path / "sub")
    bridge2.on_request("waiting")
    now2[0] += 5.1
    bridge2.tick()
    assert launched2 == []
    assert done2 == [False]
    bridge.close()
    bridge2.close()


def test_cancel_when_waiting_ends_stops_and_ignores_late_completion(tmp_path):
    bridge, _, launched, done, stops, _ = _make_bridge(tmp_path)
    bridge.on_status("can", "run4")
    bridge.on_request("waiting")
    assert len(launched) == 1
    bridge.on_request("idle")
    assert launched[0].cancelled is True
    assert len(stops) == 1
    launched[0].cb(0)
    assert done == []
    bridge.close()
