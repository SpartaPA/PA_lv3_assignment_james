from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from rest import CARRY, GRIPPER_JOINT, JOINTS, REST, VMAX, classify_probe, plan, rest_error, rest_reached, run_rest


class ClassifyProbeTests(unittest.TestCase):
    def test_negative_open_direction(self):
        self.assertEqual(classify_probe(0.0103, 0.0151, -0.0017, 0.012), (0.0151, -1))

    def test_positive_open_direction(self):
        self.assertEqual(classify_probe(0.0103, 0.0223, 0.0055, 0.012), (0.0055, 1))

    def test_both_probes_move_full_distance(self):
        self.assertIsNone(classify_probe(0.0103, 0.0223, -0.0017, 0.012))

    def test_neither_probe_moves_far(self):
        self.assertIsNone(classify_probe(0.0103, 0.0113, 0.0093, 0.012))


class PlanTests(unittest.TestCase):
    def test_extended_arm_goes_directly_to_front_rest(self):  # 12-11: 쉬는 자세 = 정면 주행 자세, CARRY 안 거침
        q_now = [CARRY[0], -1.0, CARRY[2], CARRY[3]]
        poses, durations = plan(q_now)
        self.assertEqual(poses, [REST])
        self.assertAlmostEqual(durations[0], max(0.75, max(abs(a - b) for a, b in zip(q_now, REST)) / VMAX))

    def test_folded_arm_goes_directly_to_rest(self):
        self.assertEqual(plan(CARRY)[0], [REST])

    def test_minimum_duration(self):
        self.assertEqual(plan(REST), ([REST], [0.75]))  # 2026-12-06: rest min segment 1.5 -> 0.75 s (user asked 2x speed)


class RestRetryTests(unittest.TestCase):
    def test_arrival_requires_all_finite_joints_and_strict_threshold(self):
        self.assertTrue(rest_reached(rest_error(REST)))
        self.assertFalse(rest_reached(0.1))
        self.assertFalse(rest_reached(rest_error([*REST[:3], float("nan")])))
        self.assertFalse(rest_reached(rest_error(REST[:3])))

    def test_retry_replans_and_stops_at_arrival_or_four_retries(self):
        for arrives in (True, False):
            with self.subTest(arrives=arrives):
                now = 0.0
                arm_commands = []
                stop_times = []
                node = Mock()
                rclpy = Mock()

                def create_publisher(_msg_type, topic, _depth):
                    if topic == "/pick/stop":
                        return SimpleNamespace(publish=lambda _msg: stop_times.append(now))
                    self.assertEqual(topic, "/arm_controller/joint_trajectory")
                    return SimpleNamespace(publish=arm_commands.append)

                def spin_once(_node, timeout_sec):
                    nonlocal now
                    now += timeout_sec
                    if not node.create_subscription.called:
                        return
                    if not arm_commands:
                        q = [CARRY[0], -1.0, *CARRY[2:]]
                    elif arrives and len(arm_commands) >= 2:
                        q = REST
                    else:
                        q = CARRY
                    callback = node.create_subscription.call_args.args[2]
                    callback(SimpleNamespace(name=JOINTS, position=q))

                node.create_publisher.side_effect = create_publisher
                rclpy.spin_once.side_effect = spin_once
                trajectory = lambda: SimpleNamespace(points=[])
                point = lambda: SimpleNamespace(time_from_start=SimpleNamespace())
                output = StringIO()
                with patch("rest.time.monotonic", side_effect=lambda: now), redirect_stdout(output):
                    code = run_rest(rclpy, node, object, object, trajectory, point, True, object)

                self.assertEqual(code, 0 if arrives else 1)
                self.assertEqual(len(stop_times), 5)
                for i, stamp in enumerate(stop_times):
                    self.assertAlmostEqual(stamp, 0.1 * i)
                self.assertEqual(len(arm_commands), 2 if arrives else 5)
                self.assertEqual([p.positions for p in arm_commands[0].points], [REST])
                self.assertEqual([p.positions for p in arm_commands[1].points], [REST])
                self.assertEqual(output.getvalue().count("REST retry "), 1 if arrives else 4)


class RestGripperSafetyTests(unittest.TestCase):
    def _run_with_gripper(self, *, start_raw, bringup_calib=None, reject_on_probe=False,
                          min_raw=0.033):
        now = 0.0
        raw = start_raw
        callbacks = {}
        gripper_cmds = []
        node = Mock()
        rclpy = Mock()
        reliable, transient_local = object(), object()
        qos_module = SimpleNamespace(
            QoSProfile=SimpleNamespace,
            ReliabilityPolicy=SimpleNamespace(RELIABLE=reliable),
            DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL=transient_local),
        )
        calib_subscribed_at = None

        def create_subscription(_msg_type, topic, cb, qos):
            nonlocal calib_subscribed_at
            callbacks[topic] = cb
            if topic == "/gripper_calib":
                self.assertEqual(qos.depth, 1)
                self.assertIs(qos.reliability, reliable)
                self.assertIs(qos.durability, transient_local)
                calib_subscribed_at = now

        def create_publisher(_msg_type, topic, _depth):
            if topic == "/gripper_controller/joint_trajectory":
                self.assertIsNotNone(calib_subscribed_at)
                self.assertAlmostEqual(now - calib_subscribed_at, 2.0 if bringup_calib is None else 0.05)

                def pub(msg):
                    nonlocal raw
                    target = msg.points[-1].positions[0]
                    gripper_cmds.append(target)
                    if reject_on_probe and len(gripper_cmds) == 1 and "/safety/events" in callbacks:
                        callbacks["/safety/events"](SimpleNamespace(
                            channel="gripper", verdict="reject", reason="limit", source="topic"))
                        return
                    raw = max(target, min_raw)
                return SimpleNamespace(publish=pub)
            return SimpleNamespace(publish=lambda _msg: None)

        def spin_once(_node, timeout_sec):
            nonlocal now
            now += timeout_sec
            if "/joint_states" in callbacks:
                callbacks["/joint_states"](SimpleNamespace(
                    name=[*JOINTS, GRIPPER_JOINT], position=[*REST, raw]))
            if bringup_calib is not None and "/gripper_calib" in callbacks:
                callbacks.pop("/gripper_calib")(SimpleNamespace(data=bringup_calib))

        node.create_subscription.side_effect = create_subscription
        node.create_publisher.side_effect = create_publisher
        rclpy.spin_once.side_effect = spin_once
        trajectory = lambda: SimpleNamespace(points=[])
        point = lambda: SimpleNamespace(time_from_start=SimpleNamespace())
        with TemporaryDirectory() as tmp:
            calib_file = Path(tmp) / "calib.json"
            output = StringIO()
            with (patch("rest.time.monotonic", side_effect=lambda: now),
                  patch.dict("sys.modules", {"rclpy.qos": qos_module}),
                  redirect_stdout(output)):
                code = run_rest(
                    rclpy, node, object, object, trajectory, point, False, object,
                    safety_event_type=object, calib_msg_type=object, calib_path=calib_file,
                )
            data = json.loads(calib_file.read_text()) if calib_file.exists() else None
            return code, gripper_cmds, data, output.getvalue()

    def test_preclose_with_matching_sign_writes_calibration(self):
        code, cmds, data, out = self._run_with_gripper(start_raw=0.060, bringup_calib=[0.033, 1])
        self.assertEqual(code, 0)
        self.assertIn("bringup calib: closed_raw=0.033000 open_sign=+1\n", out)
        self.assertIn("pre-closing", out)
        # First gripper command closes before probing (0.033 - 0.002 = 0.031)
        self.assertAlmostEqual(cmds[0], 0.031)
        self.assertIsNotNone(data)
        self.assertEqual(data["open_sign"], 1)
        self.assertAlmostEqual(data["closed_raw"], 0.033)

    def test_preclose_misses_target_and_restores_original_start(self):
        code, cmds, data, out = self._run_with_gripper(
            start_raw=0.060, bringup_calib=[0.033, 1], min_raw=0.040)
        self.assertEqual(code, 1)
        self.assertEqual(len(cmds), 2)
        self.assertAlmostEqual(cmds[0], 0.031)
        self.assertAlmostEqual(cmds[-1], 0.060)
        self.assertIsNone(data)
        self.assertIn("GRIPPER pre-close did not reach target", out)
        self.assertIn("-> restored to start", out)

    def test_preclose_with_opposite_sign_restores_original_start(self):
        code, cmds, data, out = self._run_with_gripper(
            start_raw=0.010, bringup_calib=[0.033, -1])
        self.assertEqual(code, 1)
        self.assertAlmostEqual(cmds[-1], 0.010)
        self.assertIsNone(data)
        self.assertIn("GRIPPER calib disagrees with bringup (bringup -1, probe +1) "
                      "-> restored to start; close the gripper by hand or power-cycle, then rest", out)

    def test_preclose_with_failed_classification_restores_original_start(self):
        code, cmds, data, out = self._run_with_gripper(
            start_raw=0.060, bringup_calib=[0.033, 1], min_raw=0.0)
        self.assertEqual(code, 1)
        self.assertAlmostEqual(cmds[-1], 0.060)
        self.assertIsNone(data)
        self.assertIn("GRIPPER calib disagrees with bringup (bringup +1, probe none) "
                      "-> restored to start; close the gripper by hand or power-cycle, then rest", out)

    def test_failed_classification_closes_with_bringup_calib(self):
        code, cmds, data, out = self._run_with_gripper(
            start_raw=0.033, bringup_calib=[0.030, 1], min_raw=0.0)
        self.assertEqual(code, 3)
        self.assertAlmostEqual(cmds[-1], 0.030 - 0.002)
        self.assertIsNone(data)
        self.assertIn("-> closed with bringup calib; pick probe will re-measure", out)

    def test_failed_classification_without_bringup_returns_to_start(self):
        code, cmds, data, out = self._run_with_gripper(start_raw=0.060)
        self.assertEqual(code, 1)
        self.assertAlmostEqual(cmds[-1], 0.060)
        self.assertIsNone(data)
        self.assertIn("bringup calib: not received\n", out)
        self.assertIn("GRIPPER calib failed", out)

    def test_probe_reject_from_safety_gate_fails_without_writing_calib(self):
        code, cmds, data, out = self._run_with_gripper(
            start_raw=0.033, bringup_calib=[0.033, 1], reject_on_probe=True)
        self.assertEqual(code, 1)
        self.assertEqual(len(cmds), 1)
        self.assertIsNone(data)
        self.assertIn("SafetyGate rejected", out)
