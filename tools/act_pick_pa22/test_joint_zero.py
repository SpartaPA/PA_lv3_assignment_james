import importlib
import os


def test_round_trip_and_default(monkeypatch):
    import joint_zero
    monkeypatch.delenv("PICK_JOINT_ZERO", raising=False)
    jz = importlib.reload(joint_zero)
    assert jz.to_robot(["joint1"], [-2.36]) == [-2.36]
    monkeypatch.setenv("PICK_JOINT_ZERO", "-2.356,-0.788,-0.764,-0.072")
    jz = importlib.reload(joint_zero)
    js = jz.from_robot(["joint1", "gripper_left_joint"], [0.0, 0.01])
    assert abs(js["joint1"] + 2.356) < 1e-9 and js["gripper_left_joint"] == 0.01  # 정면 0 → pa22 −2.356
    assert abs(jz.to_robot(["joint1"], [js["joint1"]])[0]) < 1e-9
    monkeypatch.undo()
    importlib.reload(joint_zero)  # 다른 테스트에 영점이 남지 않게
