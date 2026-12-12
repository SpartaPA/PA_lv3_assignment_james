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


def narrow(limits):
    """pa22 기준 한계를 로봇 URDF 한계와 겹치는 쪽으로 좁힘. PICK_URDF_LIMITS="lo1,hi1,...,lo4,hi4" (로봇이 보고하는 값 기준).
    안 주면 그대로. Gate 는 로봇 URDF 로 검사하므로, URDF 가 pa22 보다 좁은 로봇(pa3 joint3)에서 계획이 Gate 에 거부되지 않게."""
    raw = os.environ.get("PICK_URDF_LIMITS", "")
    if not raw:
        return dict(limits)
    v = [float(x) for x in raw.split(",")]
    if len(v) != 8:
        raise ValueError("PICK_URDF_LIMITS 는 8 개 (관절 4 개 × lo,hi)")
    return {n: (max(lo, v[2 * i] + ZERO[n]), min(hi, v[2 * i + 1] + ZERO[n]))
            for i, (n, (lo, hi)) in enumerate(limits.items())}
