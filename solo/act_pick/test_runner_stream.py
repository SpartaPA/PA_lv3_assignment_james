from io import BytesIO
import json
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest
from PIL import Image

import act_runner
from act_runner import STREAM_MOVE_TIME, STREAM_PERIOD, STREAM_TIMEOUT, StreamTargets, stream_step


def test_ensemble_aligns_overlapping_predictions_and_weights_oldest_first():
    targets = StreamTargets(10.0, k=np.log(2))
    targets.add(0, np.array([[0], [1], [4], [12]]))
    targets.add(1, np.array([[20], [10], [30]]))
    np.testing.assert_allclose(targets.take(10.2), [6])


def test_step_reaches_large_target_over_several_bounded_moves():
    target = np.array([0.21, -0.105])
    current = np.zeros(2)
    for _ in range(3):
        step = stream_step(current, target, 0.09)
        assert max(abs(step - current)) <= 0.09
        current = step
    np.testing.assert_allclose(current, target)


def test_timer_skips_empty_and_expired_ticks_without_sending_hold_points():
    targets = StreamTargets(0.0, k=0.01)
    assert targets.take(0.0) is None
    targets.add(0, np.array([[0], [1], [2], [3]]))
    assert targets.take(0.0)[0] == 0
    assert targets.take(STREAM_PERIOD - 0.01) is None
    assert targets.take(STREAM_PERIOD)[0] == 2
    assert targets.take(0.4) is None
    assert targets.take(1.0) is None


class SimulatedReply:
    def __init__(self, now, ready, chunk):
        self.now = now
        self.ready = ready
        self.chunk = chunk

    def done(self):
        return self.now() >= self.ready

    def result(self):
        return {"chunk": self.chunk, "ms": 42}


def simulate_runner(tmp_path, scenario, *runner_args):
    jpeg = BytesIO()
    Image.new("RGB", (8, 8)).save(jpeg, format="JPEG")
    frame = jpeg.getvalue()
    now = 0.0
    q = np.array([-2.36, -1.96, -0.25, 0.918])
    original_q = q.copy()
    raw = 0.126 if scenario in ("approach_path", "topic_grip_reject") else 0.1
    stop_time = None
    sent = []
    requests = []
    events = []
    callbacks = {}
    stopped = set()
    close_times = []
    rclpy = Mock()
    rclpy.ok.return_value = True
    node, stop_node = Mock(), Mock()
    rclpy.create_node.side_effect = [node, stop_node]
    node.create_subscription.side_effect = lambda _, topic, fn, qos: callbacks.update({topic: fn})

    def publish(topic, msg):
        nonlocal q, raw
        if not msg.header.stamp.sec:
            arm = "arm_controller" in topic
            current = q if arm else [raw]
            first = 0.5 if arm else 0.3
            vmax = 0.4 if arm else 0.025
            assert len(msg.points) >= 2
            previous = 0.0
            for point in msg.points:
                duration = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
                assert duration >= first and duration > previous
                assert max(abs(np.array(point.positions) - current)) <= vmax * (duration - previous) + 1e-9
                previous, current = duration, point.positions
            if scenario == "topic_grip_reject" and not arm:
                events.append(SimpleNamespace(channel="gripper", verdict="reject", reason="test",
                                              source="topic", source_stamp=SimpleNamespace(sec=0, nanosec=0)))
            if "gripper" in topic:
                close_times.append(now)
                if scenario == "approach_path":
                    raw = 0.115
                else:
                    raw = msg.points[-1].positions[0]
            return
        channel = "arm" if "arm_controller" in topic else "gripper"
        point, = msg.points
        if channel == "arm":
            target = np.array(point.positions)
            assert max(abs(target - q)) <= 0.1
            assert point.time_from_start.nanosec / 1e9 == STREAM_MOVE_TIME
            sent.append((now, msg.header.stamp))
            if scenario != "idle_before_cancel" or len(sent) != 3:
                q = target
            else:
                q = target - [0.04, 0, 0, 0]
        if channel == "gripper" and scenario in ("drain_cancel", "drain_wait", "idle_before_cancel"):
            raw = point.positions[0]
        verdict = "reject" if scenario == "reject" and channel == "gripper" else "accept"
        if scenario != "lost_ack" or len(requests) >= 3:
            events.append(SimpleNamespace(channel=channel, verdict=verdict, reason="test", source="stream",
                                          source_stamp=msg.header.stamp))

    node.create_publisher.side_effect = lambda _, topic, qos: SimpleNamespace(
        publish=lambda msg: publish(topic, msg))

    def spin_once(spinning_node, timeout_sec):
        nonlocal now, q, stop_time
        if spinning_node is stop_node:
            return
        now += timeout_sec
        assert now < 12
        callbacks["/camera/color/image_raw/compressed"](SimpleNamespace(data=frame))
        delayed = scenario == "delayed_joints" and 0.3 <= now < 1.8
        if not delayed and (scenario != "stale" or not sent):
            callbacks["/joint_states"](SimpleNamespace(
                name=[*act_runner.JOINTS, "gripper_left_joint"], position=[*q, raw]))
        for event in events:
            callbacks["/safety/events"](event)
        events.clear()
        timeout = 0.24 if scenario == "drain_cancel" else STREAM_TIMEOUT
        should_cancel = (scenario in ("timeout", "repeated_timeout") or
                         (scenario in ("drain_cancel", "idle_before_cancel") and len(sent) == 3))
        if should_cancel and sent and now - sent[-1][0] > timeout and sent[-1][0] not in stopped:
            stopped.add(sent[-1][0])
            stop_time = now
            q = original_q + [0.03, 0, 0, 0]
            for reason in ("연속 명령이 0.50 s 넘게 끊김 → 현재 위치에서 정지", "취소됨"):
                callbacks["/safety/events"](SimpleNamespace(
                    channel="arm", verdict="stop", reason=reason, source="stream", source_stamp=sent[-1][1]))
        callbacks["/safety/status"](SimpleNamespace(
            arm_busy=bool(sent and now - sent[-1][0] < STREAM_MOVE_TIME),
            estop_latched=False, heartbeat_ok=True))

    rclpy.spin_once.side_effect = spin_once

    def async_reply(_act, _img, state, _env):
        requests.append((now, state))
        delay = 0.04 if len(requests) != 2 else (1.3 if scenario == "timeout" else 0.65)
        length = 3 if scenario in ("timeout", "repeated_timeout") else 20
        if scenario == "repeated_timeout" and len(requests) % 2 == 0:
            delay = 1.3
        grip = [0] * length
        if scenario in ("drain_cancel", "drain_wait", "idle_before_cancel"):
            grip = [0.026] * 4 + [0.0] * (length - 4)
        chunk = [[-2.10, -1.96, -0.25, 0.918, g] for g in grip]
        if scenario == "rule_floor":
            chunk = [point[:4] for point in chunk]
        return SimulatedReply(lambda: now, now + delay, chunk)

    msg = SimpleNamespace(SafetyEvent=type("SafetyEvent", (), {"source_stamp": None, "source": None}),
                          SafetyStatus=object)
    parameter_client = Mock()
    parameter_client.wait_for_services.return_value = True
    parameter_client.get_parameters.return_value.done.return_value = True
    parameter_client.get_parameters.return_value.exception.return_value = None
    parameter_client.get_parameters.return_value.result.return_value = SimpleNamespace(
        values=[SimpleNamespace(bool_value=value) for value in
                (True, scenario != "stream_disabled", False)])
    modules = {
        "rclpy.parameter_client": SimpleNamespace(AsyncParameterClient=lambda *_: parameter_client),
        "rclpy": rclpy,
        "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
        "sensor_msgs.msg": SimpleNamespace(CompressedImage=object, JointState=object, CameraInfo=object),
        "std_msgs.msg": SimpleNamespace(Empty=object),
        "trajectory_msgs.msg": SimpleNamespace(
            JointTrajectory=lambda: SimpleNamespace(points=[], header=SimpleNamespace(stamp=SimpleNamespace(sec=0))),
            JointTrajectoryPoint=lambda: SimpleNamespace(time_from_start=SimpleNamespace())),
        "recycle_interfaces.msg": msg,
    }
    return_path = Mock(wraps=act_runner.return_path)
    with patch.dict(sys.modules, modules), patch.multiple(
        act_runner, RUNS_DIR=tmp_path, ask_act_async=async_reply, return_path=return_path,
        time=SimpleNamespace(monotonic=lambda: now, time=lambda: now, strftime=lambda _: "test",
                             time_ns=lambda: int((1000 + now) * 1e9)),
    ):
        rc = act_runner.main(
            ["--command", "can", "--ckpt", "mock", "--no-lens", "--stream", "--execute",
             "--gripper-mode", "model", "--gripper-closed", "0.1", "--gripper-open-sign", "1",
             "--floor-z", "0", "--grasp-zmax", "0", "--return-to", "none", "--max-cycles", "4", "--record-dir", str(tmp_path / "episodes"),
             *runner_args],
            servers={"act": Mock(), "act_ckpt": "mock", "lens": None},
        )
    if scenario == "approach_path":
        assert len(return_path.call_args.args[0]) >= 3
    if scenario in ("drain_cancel", "repeated_timeout", "idle_before_cancel"):
        assert not close_times
    if scenario == "drain_wait":
        assert close_times and close_times[0] >= requests[1][0] + 0.65
    rows = [json.loads(line) for line in (tmp_path / "test" / "log.jsonl").read_text().splitlines()]
    return rc, rows, np.array([t for t, _ in sent]), requests, stop_time


def test_sender_keeps_sending_during_slow_inference(tmp_path):
    rc, log, sent, requests, _ = simulate_runner(tmp_path, "slow", "--retry-empty", "0")
    assert rc == 2
    second_query = requests[1][0]
    during_query = sent[(sent > second_query) & (sent < second_query + 0.65)]
    assert len(during_query) >= 2
    assert min(np.diff(sent)) >= STREAM_PERIOD - 1e-9
    assert max(np.diff(sent)) < STREAM_TIMEOUT
    assert any(row.get("ms") == 42 for row in log)


def test_gate_timeout_resumes_with_new_joint_state_after_idle(tmp_path):
    rc, log, sent, requests, stop_time = simulate_runner(tmp_path, "timeout", "--retry-empty", "0")
    assert rc == 2
    assert stop_time is not None
    assert max(np.diff(sent)) > STREAM_TIMEOUT
    resumes = [row for row in log if row["event"] == "stream_resume"]
    assert len(resumes) == 1
    assert resumes[0]["count"] == 1
    assert next(state for t, state in requests if t > stop_time)[0] == pytest.approx(-2.33)


def test_lost_gate_ack_pauses_then_recovers(tmp_path):
    rc, log, sent, _, _ = simulate_runner(tmp_path, "lost_ack", "--retry-empty", "0")
    assert rc == 2
    assert any(row.get("reason") == "missing Gate verdict" for row in log)
    assert any(row["event"] == "stream_resume" for row in log)
    assert max(np.diff(sent)) > STREAM_TIMEOUT


@pytest.mark.parametrize(("scenario", "status"), [
    ("stale", "HOLD(stale_frame)"),
    ("reject", "HOLD(gate_reject)"),
])
def test_stream_stops_on_stale_joints_and_gripper_gate_rejection(tmp_path, scenario, status):
    rc, log, sent, _, _ = simulate_runner(tmp_path, scenario)
    assert rc == 1
    assert log[-1]["status"] == status
    if scenario == "reject":
        assert len(sent) == 1


def test_stream_records_approach_before_gripper_opens(tmp_path):
    rc, *_ = simulate_runner(tmp_path, "approach_path", "--retry-empty", "0",
                             "--return-to", "start", "--grip-follow-ratio", "0")
    assert rc == 0


@pytest.mark.parametrize("scenario", ["drain_cancel", "repeated_timeout"])
def test_stream_cancellation_exhausts_resume_budget_without_closing(tmp_path, scenario):
    budget = "0" if scenario == "drain_cancel" else "1"
    rc, log, *_ = simulate_runner(tmp_path, scenario, "--stream-resume", budget,
                                  "--retry-empty", "0", "--open-min", "0.005")
    assert rc == 1
    assert log[-1]["status"] == "HOLD(stream_timeout)"
    assert sum(row["event"] == "stream_resume" for row in log) == int(budget)


def test_stream_waits_for_inflight_reply_before_closing(tmp_path):
    rc, *_ = simulate_runner(tmp_path, "drain_wait", "--open-min", "0.005",
                             "--retry-empty", "0")
    assert rc == 2


def test_stream_disabled_exits_before_motion(tmp_path):
    rc, rows, sent, requests, _ = simulate_runner(tmp_path, "stream_disabled")
    assert rc == 1
    assert rows[-1]["status"] == "HOLD(stream_disabled)"
    assert not len(sent) and not requests


def test_stream_waits_for_fresh_joints_on_entry(tmp_path):
    _, _, sent, requests, _ = simulate_runner(tmp_path, "delayed_joints", "--retry-empty", "0")
    assert len(sent) and requests[0][0] >= 1.8


def test_multipt_topic_gripper_rejection_is_seen_in_stream_mode(tmp_path):
    rc, log, *_ = simulate_runner(tmp_path, "topic_grip_reject", "--retry-empty", "0")
    assert rc == 1
    assert log[-1]["status"] == "HOLD(gripper_close_failed)"


def test_stream_idle_before_cancel_does_not_arrive_short_of_target(tmp_path):
    rc, log, _, _, _ = simulate_runner(tmp_path, "idle_before_cancel", "--stream-resume", "0",
                                       "--retry-empty", "0", "--open-min", "0.005")
    assert rc == 1
    assert log[-1]["status"] == "HOLD(stream_timeout)"
    assert any(row.get("reason") == "last arm target not reached" for row in log)
