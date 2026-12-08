"""2026-12-07 --lock-j1 tests (CPU, no ROS)."""
import math
from pathlib import Path

import numpy as np
import pytest

import act_runner as ar

SRC = (Path(__file__).resolve().parent / "act_runner.py").read_text(encoding="utf-8")


def test_lock_joint1_replaces_only_joint1_and_keeps_input():
    chunk = np.array([[-2.0, 0.1, 0.2, 0.3, 0.01], [-1.9, 0.2, 0.3, 0.4, 0.02]], dtype=np.float32)
    before = chunk.copy()
    out = ar.lock_joint1(chunk, -2.3456789)
    assert out.dtype == np.float64
    assert np.all(out[:, 0] == -2.3456789)
    assert np.array_equal(out[:, 1:], chunk[:, 1:].astype(float))
    assert np.array_equal(chunk, before)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_lock_joint1_rejects_nonfinite(bad):
    with pytest.raises(ValueError):
        ar.lock_joint1(np.zeros((2, 5)), bad)


def test_lock_j1_value_ok_invalid_and_limit():
    assert ar.lock_j1_value([-2.36, 0, 0, 0]) == (-2.36, None)
    assert ar.lock_j1_value([math.nan, 0, 0, 0]) == (None, "HOLD(lock_j1_invalid)")
    assert ar.lock_j1_value(None) == (None, "HOLD(lock_j1_invalid)")
    assert ar.lock_j1_value([]) == (None, "HOLD(lock_j1_invalid)")
    lo, hi = ar.LIMITS["joint1"]
    assert ar.lock_j1_value([lo - 0.01, 0, 0, 0]) == (None, "HOLD(lock_j1_limit)")
    assert ar.lock_j1_value([hi + 0.01, 0, 0, 0]) == (None, "HOLD(lock_j1_limit)")


def test_option_and_both_application_sites_present():
    assert '"--lock-j1"' in SRC
    # stream and non-stream chunk paths both apply the lock after validation
    assert SRC.count('chunk = lock_joint1(chunk, st["lock_j1"])') == 2
    # the lock is reset and re-measured at every ACT (re)entry
    assert SRC.count('st["lock_j1"] = None') == 1


def test_act_input_state_virtual_j1():
    state = [-2.81, 0.1, -1.2, 1.0, 0.02]
    assert ar.act_input_state(state, None, -2.36) is state
    assert ar.act_input_state(state, -2.81, None) is state
    out = ar.act_input_state(state, -2.81, -2.36)
    assert out == [-2.36, 0.1, -1.2, 1.0, 0.02] and state[0] == -2.81
    assert SRC.count("act_input_state(state, st.get(\"lock_j1\"), a.virtual_j1)") == 2


def test_classify_gripper_probe():
    d = 0.02
    assert ar.classify_gripper_probe(0.108, 0.108 + 0.02, 0.108 - 0.0002, d) == (0.108 - 0.0002, 1)
    assert ar.classify_gripper_probe(0.108, 0.108 + 0.0003, 0.108 - 0.019, d) == (0.108 + 0.0003, -1)
    # slightly open start: closed side moves a little, open side the full step
    assert ar.classify_gripper_probe(0.100, 0.120, 0.096, d) == (0.096, 1)
    # stalled motor (12:07 rest): nothing moves
    assert ar.classify_gripper_probe(0.109273, 0.109480, 0.109213, d) is None
    # both sides move fully: inconclusive
    assert ar.classify_gripper_probe(0.10, 0.12, 0.08, d) is None
