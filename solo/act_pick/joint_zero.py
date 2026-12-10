"""로봇마다 다른 관절 영점. PICK_JOINT_ZERO="z1,z2,z3,z4" = (이 코드가 쓰는 pa22 값) − (로봇이 보고하는 값).
안 주면 0 (pa22 그대로). 표준 URDF 영점 로봇(papimon)은 ik_finish_pa22.PA22_ZERO 와 같은 값."""
import os

_Z = [float(v) for v in os.environ.get("PICK_JOINT_ZERO", "0,0,0,0").split(",")]
if len(_Z) != 4:
    raise ValueError("PICK_JOINT_ZERO 는 4 개")
ZERO = dict(zip(("joint1", "joint2", "joint3", "joint4"), _Z))


def from_robot(names, positions):
    """/joint_states → pa22 기준 dict. 팔 관절 아닌 것(그리퍼)은 그대로."""
    return {n: p + ZERO.get(n, 0.0) for n, p in zip(names, positions)}


def to_robot(names, q):
    """pa22 기준 목표 → 로봇에 보낼 값."""
    return [float(v) - ZERO.get(n, 0.0) for n, v in zip(names, q)]
