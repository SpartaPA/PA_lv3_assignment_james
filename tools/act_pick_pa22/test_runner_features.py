"""Runner feature tests with a fake camera, Safety Gate, and measured feedback."""
from io import BytesIO
from pathlib import Path
import json
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from PIL import Image
import pytest

import act_runner as runner
from lens_server import parse_verify_class
from rest import FOLDED as REST, REST as FRONT_REST


@pytest.mark.parametrize(("command", "answer", "cls"), [
    ("종이컵을 집어", "A paper cup.", "carton"),
    ("구겨진 종이를 집어", "Crumpled paper.", "carton"),
    ("유리병을 집어", "A glass bottle.", "pet"),
    ("플라스틱 병을 집어", "bottle", "pet"),
])
def test_expanded_crop_classes(command, answer, cls):
    result = {"decision": "found", "boxes": [[20, 30, 40, 50]],
              "verify_class": parse_verify_class(answer)}
    assert runner.infer_class(command) == cls
    assert runner.classify_lens_try(cls, result, 100, 100)[0] == "ok"
    assert runner.classify_lens_try("can", result, 100, 100)[0] == "wrong_class"
    assert runner.env_vector(cls)[:3] == [float(c == cls) for c in runner.CLASSES]


def test_sweep_outside_limits_or_rest_skips_motion():
    move, lens = Mock(), Mock()
    assert runner.check_sweep(REST, 4.0, move, lens) == ("absent", None)
    assert runner.check_sweep([REST[0], REST[1] + 0.2, *REST[2:]], 0.5,
                              move, lens) == ("absent", None)
    move.assert_not_called()
    lens.assert_not_called()


def test_sweep_skips_one_limit_and_keeps_last_reason():
    move = Mock(return_value=None)
    lens = Mock(return_value=("far", object()))
    runner.check_sweep([-4.3, *REST[1:]], 0.5, move, lens)
    assert [call.args[0] for call in move.call_args_list] == ["plus", "rest"]
    lens.side_effect = [("ambiguous", object()), ("wrong_class", object())]
    assert runner.check_sweep(REST, 0.5, move, lens)[0] == "wrong_class"


@pytest.mark.parametrize("move_failure", [None, "HOLD(gate_reject)"])
def test_sweep_restores_joint1_after_failure(move_failure):
    move = Mock(side_effect=[move_failure, None])
    lens = Mock(return_value=("ERROR(lens)", None))
    assert runner.check_sweep(REST, 0.5, move, lens) == (move_failure or "ERROR(lens)", None)
    move.assert_called_with("rest", REST[0])


@pytest.mark.parametrize("status", ["gate_reject", "limit", "stopped", "gripper_follow", "stale_frame"])
def test_safety_hold_is_never_retried(status):
    outcome = f"HOLD({status})"
    assert not runner.retry_empty(outcome, 0, 2)
    assert runner.exit_code(outcome) == 1


@pytest.fixture
def simulate_pick(monkeypatch, tmp_path):
    def run(*options, lens_replies, hold_on_close=2, open_sign=1, close_failure=None, stop_during_lens=False, arm_failure=None, restore_busy=0, never_idle=False, cleanup_failures=False, settle_delay=None, aim=False, probe_mode=None, initial_raw=0.1, skip_gripper_js_on_open=False, emit_arm_event=True):
        now = 0.0
        q = list(REST)
        raw = initial_raw
        closes = 0
        probing = "--probe-gripper" in options
        callbacks, arm_goals, gripper_goals = {}, [], []
        late_stop = False
        busy_until = 0.0
        restore_attempts = 0
        pending_arm = None
        jpeg = BytesIO()
        Image.new("RGB", (100, 100)).save(jpeg, format="JPEG")
        frame = jpeg.getvalue()
        node, stop_node = Mock(), Mock()
        node.create_subscription.side_effect = lambda _, topic, cb, qos: callbacks.update({topic: cb})

        def publish(msg):
            nonlocal q, raw, closes, late_stop, busy_until, restore_attempts, pending_arm, probing
            goal = msg.points[-1].positions
            if msg.joint_names == runner.JOINTS:
                arm_goals.append(list(goal))
                if restore_busy and goal == REST:
                    restore_attempts += 1
                    assert now >= busy_until
                    if restore_attempts <= restore_busy:
                        busy_until = now + 0.2
                        callbacks["/safety/events"](SimpleNamespace(
                            channel="arm", verdict="reject", reason="이전 arm 궤적 실행 중 (먼저 취소)",
                            source="topic"))
                        return
                q = list(goal)
                if settle_delay is not None and len(arm_goals) == 2:
                    duration = msg.points[-1].time_from_start
                    arrival = now + duration.sec + duration.nanosec * 1e-9 + settle_delay
                    pending_arm = (arrival, list(goal))
                    q[1] += 0.12
                failure = arm_failure if len(arm_goals) == 2 else None
                verdict = "reject" if failure == "reject" else "accept"
                late_stop = failure == "stop"
                if emit_arm_event or failure is not None:
                    callbacks["/safety/events"](SimpleNamespace(channel="arm", verdict=verdict, reason="fake"))
            else:
                target, = goal
                gripper_goals.append(target)
                if probing:
                    if probe_mode == "reject":
                        callbacks["/safety/events"](SimpleNamespace(
                            channel="gripper", verdict="reject", reason="fake", source="topic"))
                        return
                    if probe_mode == "flip":
                        # Hardware actually opens in -1 direction; +0.02 hits closed hard stop at 0.101.
                        raw = min(target, 0.101)
                    else:
                        # Hardware opens in `open_sign` direction; hard stop at 0.1.
                        raw = max(target, 0.1) if open_sign == 1 else min(target, 0.1)
                    if len(gripper_goals) == 4:
                        probing = False
                    return
                actual_sign = -1 if probe_mode == "flip" else open_sign
                closed_ref = 0.101 if probe_mode == "flip" else 0.1
                closing = actual_sign * (target - closed_ref) < 0
                if closing:
                    closes += 1
                    if close_failure == "reject":
                        callbacks["/safety/events"](SimpleNamespace(
                            channel="gripper", verdict="reject", reason="fake", source="topic"))
                    if close_failure == "still":
                        return
                raw = closed_ref + actual_sign * 0.015 if closing and closes == hold_on_close else target

        node.create_publisher.return_value = SimpleNamespace(publish=publish)

        def spin_once(active_node, timeout_sec):
            nonlocal now, late_stop, pending_arm, q
            if active_node is stop_node:
                return
            now += timeout_sec
            if pending_arm is not None and now >= pending_arm[0]:
                _, q = pending_arm
                pending_arm = None
            if aim:
                callbacks["/camera/color/camera_info"](SimpleNamespace(k=[100, 0, 50]))
            callbacks["/safety/status"](SimpleNamespace(
                arm_busy=(never_idle and restore_attempts > 0) or now < busy_until))
            if late_stop:
                callbacks["/safety/events"](SimpleNamespace(channel="arm", verdict="stop", reason="fake"))
                late_stop = False
            stamp = SimpleNamespace(sec=1000, nanosec=round(now * 1e9))
            header = SimpleNamespace(stamp=stamp)
            callbacks["/camera/color/image_raw/compressed"](SimpleNamespace(data=frame, header=header))
            names = list(runner.JOINTS) if skip_gripper_js_on_open else [*runner.JOINTS, "gripper_left_joint"]
            pos = list(q) if skip_gripper_js_on_open else [*q, raw]
            callbacks["/joint_states"](SimpleNamespace(name=names, position=pos, header=header))

        shutdown = Mock()
        modules = {
            "rclpy": SimpleNamespace(ok=lambda: True, create_node=Mock(side_effect=[node, stop_node]),
                                     spin_once=spin_once, try_shutdown=shutdown),
            "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=object, JointState=object, CameraInfo=object),
            "std_msgs.msg": SimpleNamespace(Empty=object),
            "trajectory_msgs.msg": SimpleNamespace(
                JointTrajectory=lambda: SimpleNamespace(points=[]),
                JointTrajectoryPoint=lambda: SimpleNamespace(time_from_start=SimpleNamespace())),
            "recycle_interfaces.msg": SimpleNamespace(SafetyEvent=object, SafetyStatus=object),
        }
        for name, module in modules.items():
            monkeypatch.setitem(sys.modules, name, module)
        monkeypatch.setattr(runner, "RUNS_DIR", tmp_path / "logs")
        monkeypatch.setattr(runner, "time", SimpleNamespace(
            monotonic=lambda: now, time=lambda: now, strftime=lambda _: "test"))
        lens = Mock()
        replies = iter(lens_replies)

        def lens_reply(_request):
            response = next(replies)
            if stop_during_lens:
                stop_node.create_subscription.call_args.args[2](object())
            return response

        lens.ask.side_effect = lens_reply
        act = Mock()
        act.ask.return_value = {"chunk": [runner.CARRY_POSE], "ms": 1}
        servers = {"act": act, "act_ckpt": "fake", "lens": lens}
        if cleanup_failures:
            servers = None
            monkeypatch.setattr(runner, "start_lens_server", lambda: lens)
            monkeypatch.setattr(runner, "start_act_server", lambda _: act)
            lens.close.side_effect = RuntimeError("lens close failed")
            node.destroy_node.side_effect = RuntimeError("node destroy failed")
            monkeypatch.setattr(runner.RunRecorder, "finish", Mock(side_effect=OSError("recorder finish failed")))
            original_open = Path.open
            log_file = Mock()

            def write_log(line):
                if json.loads(line)["event"] in ("record_error", "end"):
                    raise OSError("log write failed")

            log_file.write.side_effect = write_log
            log_file.close.side_effect = OSError("log close failed")

            def open_path(path, *args, **kwargs):
                if path.name == "log.jsonl":
                    return log_file
                return original_open(path, *args, **kwargs)

            monkeypatch.setattr(Path, "open", open_path)
        rc = runner.main([
            "--command", "종이컵을 집어", "--ckpt", "fake", "--execute", "--env-mask-axis",
            *([] if aim else ["--no-aim"]), "--lens-tries", "1", "--lens-agree", "1", "--max-cycles", "1",
            "--gripper-closed", "0.1", "--gripper-open-sign", str(open_sign), "--floor-z", "0",
            "--record-dir", str(tmp_path / "episodes"), *options,
        ], servers=servers)
        if cleanup_failures:
            log_file.close.assert_called_once()
            lens.close.assert_called_once()
            act.close.assert_called_once()
            shutdown.assert_called_once()
        node.destroy_node.assert_called_once()
        stop_node.destroy_node.assert_called_once()
        return rc, act, arm_goals, gripper_goals

    return run


ABSENT = {"decision": "none", "boxes": []}
AXIS = [0.3, 0.45, 1.0, 0.0, 0.25]
FOUND = {"decision": "found", "boxes": [[20, 30, 40, 60]], "verify_class": "carton",
         "center": [30, 45], "mask_axis": AXIS, "mask_px": 100}


def episode_from_output(capsys, tmp_path):
    episode, = (tmp_path / "episodes").iterdir()
    assert f"REAL_AUTO_EPISODE: {episode}" in capsys.readouterr().out.splitlines()
    return episode, json.loads((episode / "meta.json").read_text())


def test_sweep_retry_and_record_through_lift(simulate_pick, capsys, tmp_path):
    rc, act, arm, gripper = simulate_pick("--lift", "0.1", "--retry-mode", "in_place",
                                          lens_replies=[ABSENT, FOUND, FOUND])
    assert rc == 0
    assert arm[0] == pytest.approx([REST[0] + 0.5, *REST[1:]])
    first, second = [call.args[0] for call in act.ask.call_args_list]
    assert first["state"][0] == pytest.approx(REST[0] + 0.5)
    assert first["env"] == second["env"] == [0, 0, 1, *AXIS, 0]
    assert gripper == pytest.approx([0.126, 0.096, 0.126, 0.096])
    table = runner.load_urdf(runner.DEFAULT_URDF)
    approach, retry_lift = arm[1:3]
    assert retry_lift[::2] == approach[::2]
    assert retry_lift[3] == approach[3]
    assert runner.ee_z(table, retry_lift) - runner.ee_z(table, approach) == pytest.approx(0.05, abs=0.004)

    episode, meta = episode_from_output(capsys, tmp_path)
    assert meta["task"] == "종이컵을 집어"
    assert meta["target_class"] == "carton"
    assert meta["status"] == "DONE(holding)"
    assert meta["retry_count"] == 1
    assert meta["retry_path"] == ["in_place"]
    assert meta["mask_axis"] == runner.INVALID_AXIS
    assert meta["act_mask_axis"] == AXIS
    assert [step["outcome"] for step in meta["sweep_results"]] == ["settled", "ok"]
    with np.load(episode / "data_raw_gripper.npz") as data:
        assert data["state"][0, :4] == pytest.approx(REST)
        assert data["state"][-1, :4] == pytest.approx(arm[-2])
        assert data["state"][-1, 4] == pytest.approx(0.115)
        assert np.all(np.diff(data["t"]) > 0)
    assert arm[-1] == runner.CARRY_POSE


def test_retry_budget_exhausted_returns_to_rest(simulate_pick, capsys, tmp_path):
    rc, act, arm, gripper = simulate_pick("--retry-empty", "1", "--retry-mode", "in_place",
                                          lens_replies=[FOUND, FOUND], hold_on_close=None)
    assert rc == 2
    assert act.ask.call_count == 2
    assert gripper == pytest.approx([0.126, 0.096, 0.126, 0.096])
    assert arm[-1] == pytest.approx(FRONT_REST)
    _, meta = episode_from_output(capsys, tmp_path)
    assert meta["status"] == "DONE(empty)"
    assert meta["retry_count"] == 1
    assert meta["mask_axis"] == pytest.approx(AXIS)


@pytest.mark.parametrize("enabled", [True, False])
def test_absent_returns_code_three(simulate_pick, capsys, tmp_path, enabled):
    flags = [] if enabled else ["--no-sweep", "--no-record"]
    rc, act, arm, gripper = simulate_pick(*flags, lens_replies=[ABSENT] * 3)
    assert rc == 3
    act.ask.assert_not_called()
    assert gripper == []
    output = capsys.readouterr().out
    assert "REAPPROACH " not in output
    if enabled:
        assert [pose[0] for pose in arm] == pytest.approx([REST[0] + 0.5, REST[0] - 0.5, REST[0]])
        episode, = (tmp_path / "episodes").iterdir()
        assert f"REAL_AUTO_EPISODE: {episode}" in output.splitlines()
        meta = json.loads((episode / "meta.json").read_text())
        assert meta["status"] == "HOLD(target_absent)"
        assert [step["phase"] for step in meta["sweep_results"]] == ["plus", "plus", "minus", "minus", "rest"]
    else:
        assert arm == []
        assert not (tmp_path / "episodes").exists()


def test_stream_tick_records_episode(tmp_path, capsys):
    from test_runner_stream import simulate_runner

    rc, *_ = simulate_runner(tmp_path, "slow", "--retry-empty", "0")
    assert rc == 2
    _, meta = episode_from_output(capsys, tmp_path)
    assert meta["num_frames"] > 1
    assert meta["status"] == "DONE(empty)"


def test_retry_lift_rejects_unfolding_and_out_of_limit_joints(monkeypatch):
    q = list(runner.CARRY_POSE)
    monkeypatch.setattr(runner, "ee_z", lambda table, pose: 3 + pose[1])
    assert runner.retry_lift_target(None, q, 0) is None
    monkeypatch.setattr(runner, "ee_z", lambda table, pose: -pose[1])
    target = runner.retry_lift_target(None, q, 0)
    assert REST[1] <= target[1] < q[1]
    assert runner.retry_lift_target(None, [0, *q[1:]], 0) is None


def test_retry_lifts_before_opening(simulate_pick, tmp_path):
    rc, *_ = simulate_pick("--retry-empty", "1", "--retry-mode", "in_place", lens_replies=[FOUND, FOUND])
    assert rc == 0
    rows = [json.loads(line) for line in (tmp_path / "logs/test/log.jsonl").read_text().splitlines()]
    lift = next(i for i, row in enumerate(rows) if row.get("event") == "retry_lift")
    opened = next(i for i, row in enumerate(rows) if row.get("label") == "retry_open")
    assert lift < opened



@pytest.mark.parametrize("open_sign", [1, -1])
@pytest.mark.parametrize("close_failure", ["reject", "still", None])
def test_close_requires_gate_and_measured_motion(simulate_pick, capsys, open_sign, close_failure):
    rc, _, arm, _ = simulate_pick("--retry-empty", "0", lens_replies=[FOUND], hold_on_close=1,
                                  open_sign=open_sign, close_failure=close_failure)
    if close_failure:
        assert rc == 1
        assert len(arm) == 1
        assert "END HOLD(gripper_close_failed)" in capsys.readouterr().out
    else:
        assert rc == 0



def test_stop_during_lens_prevents_sweep_and_gripper(simulate_pick, capsys):
    rc, act, arm, gripper = simulate_pick(lens_replies=[ABSENT], stop_during_lens=True)
    assert rc == 1
    assert not arm and not gripper
    act.ask.assert_not_called()
    assert "END HOLD(stopped)" in capsys.readouterr().out



@pytest.mark.parametrize("motion", ["lift", "return"])
@pytest.mark.parametrize("arm_failure", ["reject", "stop"])
def test_lift_and_carry_check_gate(simulate_pick, capsys, motion, arm_failure):
    opts = ["--lift", "0.1"] if motion == "lift" else []
    rc, _, arm, _ = simulate_pick(*opts, "--retry-empty", "0", lens_replies=[FOUND],
                                  hold_on_close=1, arm_failure=arm_failure)
    assert rc == 1
    assert len(arm) == 2
    assert "END HOLD(gate_reject)" in capsys.readouterr().out



@pytest.mark.parametrize("method", ["sample", "finish"])
def test_recorder_failure_preserves_pick_and_cleanup(simulate_pick, monkeypatch, capsys, method):
    failure = Mock(side_effect=RuntimeError("recording failed"))
    monkeypatch.setattr(runner.RunRecorder, method, failure)
    rc, _, arm, _ = simulate_pick("--retry-empty", "0", lens_replies=[FOUND], hold_on_close=1)
    assert rc == 0
    assert arm[-1] == runner.CARRY_POSE
    failure.assert_called_once()
    assert "Recorder error: recording failed" in capsys.readouterr().err


@pytest.mark.parametrize("command", [
    "병뚜껑을 집어", "페트병뚜껑을 집어", "페트 병뚜껑을 집어",
    "병 뚜껑을 집어", "페트 병 뚜껑을 집어", "Pick up the bottlecap",
])
def test_bottle_compounds_are_not_inferred_as_bottles(command):
    assert runner.infer_class(command) is None


@pytest.mark.parametrize("mode", ["rule", "model"])
@pytest.mark.parametrize("span", ["nan", "inf", "0", "-0.01", "0.037"])
def test_invalid_open_span_is_rejected_before_start(mode, span, capsys):
    with pytest.raises(SystemExit) as error:
        runner.main(["--command", "can", "--ckpt", "fake", "--gripper-mode", mode,
                     f"--open-span={span}"])
    assert error.value.code == 2
    assert "--open-span must be finite" in capsys.readouterr().err


@pytest.mark.parametrize("floor_z", ["0", "0.03"])
@pytest.mark.parametrize("stream", [False, True])
def test_floor_guard_in_rule_mode(simulate_pick, monkeypatch, tmp_path, floor_z, stream):
    from test_runner_stream import simulate_runner

    load = Mock(wraps=runner.load_urdf)
    guard = Mock(wraps=runner.floor_hold)
    monkeypatch.setattr(runner, "load_urdf", load)
    monkeypatch.setattr(runner, "floor_hold", guard)
    flags = ["--floor-z", floor_z, "--retry-empty", "0", "--gripper-mode", "rule", "--no-record"]
    if stream:
        rc, *_ = simulate_runner(tmp_path, "rule_floor", *flags)
        assert rc == 2
    else:
        rc, *_ = simulate_pick(*flags, lens_replies=[FOUND], hold_on_close=1)
        assert rc == 0
    if float(floor_z) > 0:
        load.assert_called_once()
        assert guard.called
    else:
        load.assert_not_called()
        guard.assert_not_called()


@pytest.mark.parametrize(("busy_rejects", "never_idle", "attempts", "code", "status"), [
    (2, False, 3, 3, "HOLD(target_absent)"),
    (4, False, 4, 1, "HOLD(sweep_restore_failed)"),
    (1, True, 1, 1, "HOLD(sweep_restore_failed)"),
])
def test_sweep_restore_retries_only_after_gate_idle(
        simulate_pick, capsys, busy_rejects, never_idle, attempts, code, status):
    rc, _, arm, _ = simulate_pick(lens_replies=[ABSENT] * 3,
                                  restore_busy=busy_rejects, never_idle=never_idle)
    assert rc == code
    assert arm[2:] == [REST] * attempts
    assert f"END {status}" in capsys.readouterr().out


@pytest.mark.parametrize("command", ["맥주병을 집어", "소주병을 집어", "유리병", "병에서 꺼내"])
def test_korean_bottle_nouns_and_particles(command):
    assert runner.infer_class(command) == "pet"


def test_cleanup_continues_after_recorder_log_server_and_node_errors(simulate_pick, capsys):
    rc, *_ = simulate_pick("--retry-empty", "0", lens_replies=[FOUND],
                           hold_on_close=1, cleanup_failures=True)
    assert rc == 0
    stderr = capsys.readouterr().err
    for failure in ("recorder finish failed", "log write failed", "log close failed",
                    "lens close failed", "node destroy failed"):
        assert failure in stderr


FAR = {**FOUND, "mask_axis": [0.3, 0.41, *AXIS[2:]]}
UPDATED = {**FOUND, "center": [65, 55], "mask_axis": [0.65, 0.55, *AXIS[2:]]}


def run_log(tmp_path):
    path = tmp_path / "logs/test/log.jsonl"
    return [json.loads(line) for line in path.read_text().splitlines()]


@pytest.mark.parametrize(("last_reply", "coordinates"), [
    ({**FAR, "mask_axis": [0.65, 0.35, *AXIS[2:]]}, "cy=0.35 u=0.65"),
    ({"decision": "found", "verify_class": "carton", "boxes": [[20, 30, 22, 32]]},
     "cy=nan u=nan"),
])
def test_far_triggers_sweep_and_final_hold(simulate_pick, tmp_path, capsys, last_reply, coordinates):
    rc, act, arm, gripper = simulate_pick(lens_replies=[FAR, FAR, last_reply])
    assert rc == 4
    assert len(arm) == 3
    assert arm[-1] == pytest.approx(REST)
    assert not gripper
    act.ask.assert_not_called()
    lines = capsys.readouterr().out.splitlines()
    assert [line for line in lines if line.startswith("REAPPROACH ")] == [
        f"REAPPROACH target_far cls=carton {coordinates}",
    ]
    checks = [row for row in run_log(tmp_path) if row["event"] == "target_check"]
    assert [(row["phase"], row["outcome"]) for row in checks] == [
        ("initial", "far"), ("plus", "far"), ("minus", "far"),
    ]
    assert run_log(tmp_path)[-1]["status"] == "HOLD(target_far)"
    assert runner.classify_lens_try("carton", FAR, 100, 100, min_mask_cy=0.45)[0] == "far"
    assert runner.classify_lens_try("carton", FAR, 100, 100, min_mask_cy=0.41)[0] == "ok"


@pytest.mark.parametrize("delay", [1.0, float("inf")])
def test_retry_lift_waits_and_logs_arrival_failure(simulate_pick, tmp_path, delay):
    rc, act, _, _ = simulate_pick("--retry-mode", "in_place", lens_replies=[FOUND, UPDATED], settle_delay=delay)
    events = run_log(tmp_path)
    lift = next(row for row in events if row["event"] == "retry_lift")
    if delay == 1.0:
        assert rc == 0
        retry = next(row for row in events if row.get("phase") == "retry")
        assert retry["t"] - lift["t"] > lift["duration_s"] + 0.5
        assert act.ask.call_count == 2
    else:
        assert rc == 1
        failure = next(row for row in events if row["event"] == "motion_not_reached")
        assert failure["t"] - lift["t"] == pytest.approx(lift["duration_s"] + 2.0, abs=0.05)
        assert failure["label"] == "retry_lift"
        assert failure["actual"][1] - failure["target"][1] == pytest.approx(0.12)
        assert failure["error"] == pytest.approx([0, 0.12, 0, 0])
        assert failure["tolerance"] == 0.08
        assert act.ask.call_count == 1


def test_retry_in_place_aims_and_uses_fresh_mask(simulate_pick, tmp_path):
    rc, act, _, _ = simulate_pick("--retry-mode", "in_place", lens_replies=[FOUND, UPDATED], aim=True)
    assert rc == 0
    requests = [call.args[0] for call in act.ask.call_args_list]
    assert requests[1]["env"] == [0, 0, 1, *UPDATED["mask_axis"], 0]
    aim_events = [row for row in run_log(tmp_path) if row["event"] == "aim"]
    assert len(aim_events) == 2
    assert aim_events[1]["dj1"] < 0


def test_retry_far_returns_closed_to_rest_and_signals(simulate_pick, tmp_path, capsys):
    rc, act, arm, gripper = simulate_pick("--retry-mode", "in_place", lens_replies=[FOUND, FAR])
    assert rc == 4
    act.ask.assert_called_once()
    assert gripper == pytest.approx([0.126, 0.096])
    assert arm[-1] == pytest.approx(FRONT_REST)
    lines = capsys.readouterr().out.splitlines()
    assert [line for line in lines if line.startswith("REAPPROACH ")] == [
        "REAPPROACH target_far cls=carton cy=0.41 u=0.3",
    ]
    events = run_log(tmp_path)
    assert [row["phase"] for row in events if row["event"] == "target_check"] == ["initial", "retry"]
    assert not any(row["event"] == "sweep" for row in events)
    returned, = [i for i, row in enumerate(events) if row["event"] == "empty_return"]
    signaled, = [i for i, row in enumerate(events) if row["event"] == "reapproach"]
    assert returned < signaled
    assert {key: events[signaled][key] for key in ("status", "cls", "cy", "u")} == {
        "status": "HOLD(target_far)", "cls": "carton", "cy": 0.41, "u": 0.3,
    }
    episode, = (tmp_path / "episodes").iterdir()
    assert json.loads((episode / "meta.json").read_text())["status"] == "HOLD(target_far)"


@pytest.mark.parametrize("found_at_rest", [True, False])
def test_retry_rest_splits_recording_and_shares_budget(simulate_pick, tmp_path, found_at_rest):
    replies = [FOUND, ABSENT, ABSENT, FAR, UPDATED if found_at_rest else FAR]
    rc, act, arm, gripper = simulate_pick("--retry-empty", "1", "--retry-mode", "in_place",
                                          lens_replies=replies, hold_on_close=None)
    assert rc == (2 if found_at_rest else 4)
    assert act.ask.call_count == (2 if found_at_rest else 1)
    assert gripper == pytest.approx([0.126, 0.096] * act.ask.call_count)
    assert arm[-1] == pytest.approx(FRONT_REST)
    events = run_log(tmp_path)
    returned = next(i for i, row in enumerate(events) if row["event"] == "empty_return")
    assert [row.get("label") for row in events[:returned] if row["event"] == "gripper"] == ["open", "close"]
    assert sum(row["event"] == "retry_lift" for row in events) == 1
    if found_at_rest:
        assert act.ask.call_args.args[0]["env"] == [0, 0, 1, *UPDATED["mask_axis"], 0]
    episodes = sorted((tmp_path / "episodes").iterdir())
    assert len(episodes) == 2
    old, new = [json.loads((episode / "meta.json").read_text()) for episode in episodes]
    assert old["status"] == "DONE(empty)"
    assert new["status"] == ("DONE(empty)" if found_at_rest else "HOLD(target_far)")
    assert old["retry_path"] == new["retry_path"] == ["rest"]
    with np.load(episodes[1] / "data_raw_gripper.npz") as data:
        assert data["state"][0] == pytest.approx([*FRONT_REST, 0.096])


def test_retry_lift_settle_tolerance_override(simulate_pick, tmp_path):
    rc, act, _, _ = simulate_pick("--settle-tol", "0.13", "--retry-mode", "in_place",
                                  lens_replies=[FOUND, UPDATED], settle_delay=float("inf"))
    assert rc == 0
    assert act.ask.call_count == 2
    assert not any(row["event"] == "motion_not_reached" for row in run_log(tmp_path))


def test_retry_default_rest_returns_without_in_place_lift(simulate_pick, tmp_path):
    rc, act, arm, gripper = simulate_pick("--retry-empty", "1", lens_replies=[FOUND, UPDATED], aim=True)
    assert rc == 0
    assert act.ask.call_count == 2
    events = run_log(tmp_path)
    assert not any(row["event"] == "retry_lift" for row in events)
    assert [row["event"] for row in events if row["event"] in ("empty_return", "aim")] == [
        "aim", "empty_return", "aim",
    ]
    assert [row["phase"] for row in events if row["event"] == "target_check"] == ["initial", "initial"]
    assert arm[-1] == runner.CARRY_POSE
    episodes = sorted((tmp_path / "episodes").iterdir())
    assert len(episodes) == 2
    old, new = [json.loads((ep / "meta.json").read_text()) for ep in episodes]
    assert old["status"] == "DONE(empty)"
    assert new["status"] == "DONE(holding)"


def test_probe_gripper_updates_recorder_calibration(simulate_pick, capsys, tmp_path):
    rc, _, _, _ = simulate_pick("--probe-gripper", "--retry-empty", "0",
                                lens_replies=[FOUND], hold_on_close=1, probe_mode="flip")
    assert rc == 0
    _, meta = episode_from_output(capsys, tmp_path)
    assert meta["gripper_open_sign"] == -1
    assert meta["gripper_closed_raw"] == pytest.approx(0.101)


def test_probe_gripper_gate_reject_holds(simulate_pick, tmp_path):
    rc, act, arm, _ = simulate_pick("--probe-gripper", lens_replies=[FOUND], probe_mode="reject")
    assert rc == 1
    assert arm == []
    act.ask.assert_not_called()
    assert not (tmp_path / "episodes").exists()
    events = run_log(tmp_path)
    assert events[-1]["status"] == "HOLD(gripper_probe_failed)"
    assert any(row.get("gate_reject") is True for row in events if row["event"] == "gripper_probe")


@pytest.mark.parametrize(("probe", "expected_rc", "expected_status"), [
    (True, 0, "DONE(holding)"),
    (False, 1, "HOLD(gripper_close_failed)"),
])
def test_close_blocked_when_probed(simulate_pick, tmp_path, probe, expected_rc, expected_status):
    opts = ["--probe-gripper"] if probe else []
    rc, _, _, _ = simulate_pick(*opts, "--retry-empty", "0", lens_replies=[FOUND],
                                close_failure="still")
    assert rc == expected_rc
    events = run_log(tmp_path)
    assert events[-1]["status"] == expected_status
    if probe:
        assert any(row["event"] == "gripper_close_blocked" for row in events)


def test_gripper_missing_state_on_open_holds_without_typeerror(simulate_pick, tmp_path):
    rc, act, _, _ = simulate_pick("--retry-empty", "0", lens_replies=[FOUND], skip_gripper_js_on_open=True)
    assert rc == 1
    act.ask.assert_not_called()
    assert run_log(tmp_path)[-1]["status"] == "HOLD(gripper_open_failed)"


def test_gate_verdict_timeout_does_not_double_wait(simulate_pick, tmp_path):
    rc_fast, *_ = simulate_pick("--retry-empty", "0", "--no-record", lens_replies=[FOUND],
                                hold_on_close=1, emit_arm_event=True)
    events_fast = run_log(tmp_path)
    dt_fast = (next(r for r in events_fast if r.get("label") == "close")["t"]
               - next(r for r in events_fast if r["event"] == "cycle")["t"])

    rc_none, *_ = simulate_pick("--retry-empty", "0", "--no-record", lens_replies=[FOUND],
                                hold_on_close=1, emit_arm_event=False)
    events_none = run_log(tmp_path)
    dt_none = (next(r for r in events_none if r.get("label") == "close")["t"]
               - next(r for r in events_none if r["event"] == "cycle")["t"])

    assert rc_fast == 0 and rc_none == 0
    assert dt_none == pytest.approx(dt_fast, abs=0.1)
