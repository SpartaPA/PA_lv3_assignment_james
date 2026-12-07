"""Forward kinematics for checking the end-effector height."""
import xml.etree.ElementTree as ET

import numpy as np


# pa22 로봇 전용(다른 로봇은 영점이 다름): pa22 관절값 - ZERO = 팀 URDF 관절값. 12-04 ㄱ자 자세 실측(handover_20261204.md),
# joint1 은 높이와 무관해 0. 정확도 미검증
ZERO = (0.0, -0.788, -0.764, -0.072)


def load_urdf(path):
    table = {}
    for joint in ET.parse(path).getroot().findall("joint"):
        origin = joint.find("origin")
        attrs = origin.attrib if origin is not None else {}
        xyz = np.array([float(v) for v in attrs.get("xyz", "0 0 0").split()])
        rpy = [float(v) for v in attrs.get("rpy", "0 0 0").split()]
        axis_xml = joint.find("axis")
        axis = np.array([float(v) for v in axis_xml.get("xyz").split()]) if axis_xml is not None else None
        transform = np.eye(4)
        transform[:3, :3] = _rot(rpy)
        transform[:3, 3] = xyz
        table[joint.find("child").get("link")] = (
            joint.find("parent").get("link"), joint.get("name"),
            joint.get("type"), transform, axis,
        )
    return table


def _rot(rpy):
    r, p, y = rpy
    rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def _axang(axis, angle):
    x, y, z = axis / np.linalg.norm(axis)
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * (skew @ skew)


def ee_z(table, q4):
    u = np.asarray(q4) - ZERO
    u[0] = 0
    angles = dict(zip(("joint1", "joint2", "joint3", "joint4"), u))
    chain = []
    link = "end_effector_link"
    while link != "base_footprint":
        link, name, kind, origin, axis = table[link]
        chain.append((name, kind, origin, axis))
    transform = np.eye(4)
    for name, kind, origin, axis in reversed(chain):
        transform = transform @ origin
        if kind in ("revolute", "continuous") and name in angles:
            transform[:3, :3] = transform[:3, :3] @ _axang(axis, angles[name])
    return float(transform[2, 3])


def floor_prefix(table, pts, floor_z):
    heights = [ee_z(table, q4) for q4 in pts]
    if floor_z <= 0:
        return len(pts), heights
    n = next((i for i, z in enumerate(heights) if not z >= floor_z), len(pts))
    return n, heights


def floor_hold(table, q0, pts, floor_z):
    heights = [ee_z(table, q4) for q4 in pts]
    if floor_z <= 0:
        return pts, 0, heights
    last_safe = q0
    new_pts = []
    n_held = 0
    for point, height in zip(pts, heights):
        if height >= floor_z:
            last_safe = point
            new_pts.append(point)
        else:
            new_pts.append([point[0], *last_safe[1:4]])
            n_held += 1
    return new_pts, n_held, heights
