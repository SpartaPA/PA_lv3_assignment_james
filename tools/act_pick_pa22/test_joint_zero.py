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


def test_narrow_to_robot_urdf(monkeypatch):
    import joint_zero
    monkeypatch.setenv("PICK_JOINT_ZERO", "-2.356,-0.788,-0.764,-0.072")
    monkeypatch.setenv("PICK_URDF_LIMITS", "-2.8274,2.8274,-2.15,1.5707,-0.9424,1.65,-1.3,2.0420")
    jz = importlib.reload(joint_zero)
    lim = jz.narrow({"joint1": (-4.7124, -1.5708), "joint2": (-2.95, 1.5708),
                     "joint3": (-1.75, 1.3823), "joint4": (-1.30, 2.0420)})
    assert lim["joint1"] == (-4.7124, -1.5708)                       # pa22 쪽이 좁으면 그대로
    assert abs(lim["joint3"][0] - (-1.7064)) < 1e-9                  # pa3 URDF −0.9424 + 영점 −0.764
    assert abs(lim["joint2"][1] - (1.5707 - 0.788)) < 1e-9
    assert -1.664 < lim["joint3"][0] + 0.05
    monkeypatch.undo()
    importlib.reload(joint_zero)
