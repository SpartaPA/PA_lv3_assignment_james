"""Scripted-demo planning shared by the real demonstrator (auto_demo.py) and the sim collector
(sim/act_data/collect.py). Pure geometry: URDF IK (tools/analysis/arm_ik.py) + smooth joint trajectories.
(2026-12-04)

Grasp styles (one fixed style per condition, so ACT never sees two answers to the same scene):
  side : standing object, tool tilted `pitch` below level, coming in along the joint1 radial line
  lying: lying object, tip on its centre, steepest reachable pitch (85..45 deg; straight down only reaches
         r <= 0.22 m). This 4-DOF arm has no wrist roll: the fingers always close across the radial line, so a
         lying object is only graspable when its long axis is near radial.
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "analysis"))
from act_runner import JOINTS, clamp_check  # noqa: E402
from arm_ik import ArmModel  # noqa: E402
from urdf_kin import Robot  # noqa: E402


def min_jerk(s):
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


class Planner:
    def __init__(self, urdf_path):
        self.robot = Robot.from_file(str(urdf_path))
        self.arm = ArmModel(self.robot)
        self.j1 = self.arm.T_base_j1[:3, 3]

    # ---------------------------------------------------------------- IK
    def ik(self, p, pitch, near):
        """joints (np.array) reaching tip point p with the given pitch, closest to `near`; None if unreachable."""
        best = None
        for s in self.arm.solve(np.asarray(p, float), pitch):
            q = np.array([s.q[j] for j in JOINTS])
            if clamp_check(q.tolist())[1] > 0:
                continue
            if best is None or np.sum(np.abs(q - near)) < np.sum(np.abs(best - near)):
                best = q
        return best

    def bearing(self, xy):
        return math.atan2(xy[1] - self.j1[1], xy[0] - self.j1[0])

    def radius(self, xy):
        return math.hypot(xy[0] - self.j1[0], xy[1] - self.j1[1])

    @staticmethod
    def tool_dir(yaw, pitch):
        return np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), -math.sin(pitch)])

    # ---------------------------------------------------------------- grasps
    def side_grasp(self, axis_xy, z, near, pitch_pref_deg=30.0, pregrasp=0.07, tip_advance=0.0, pitches=None):
        """standing object: tip on the object axis at height z. Tries pitches nearest the preferred one."""
        yaw = self.bearing(axis_xy)
        for pd in pitches or sorted(range(0, 71, 5), key=lambda p: abs(p - pitch_pref_deg)):
            p = math.radians(pd)
            d = self.tool_dir(yaw, p)
            grasp = np.array([axis_xy[0], axis_xy[1], z]) + d * tip_advance
            pre = grasp - d * pregrasp
            qg = self.ik(grasp, p, near)
            qp = self.ik(pre, p, near) if qg is not None else None
            if qg is not None and qp is not None:
                return dict(style="side", pitch=p, dir=d, grasp=grasp, pre=pre, q_grasp=qg, q_pre=qp, yaw=yaw)
        return None

    def lying_grasp(self, center, near, pregrasp=0.07, steepest=85, flattest=45):
        """lying object: tip on its centre, as steep as reachable (vertical only reaches r <= 0.22 m from joint1).
        The steepest reachable pitch is a fixed function of the distance, so the style stays deterministic."""
        g = self.side_grasp(np.asarray(center[:2], float), float(center[2]), near, pregrasp=pregrasp,
                            pitches=list(range(steepest, flattest - 1, -5)))
        if g is not None:
            g["style"] = "lying"
        return g

    def top_grasp(self, center, near, pregrasp=0.07, tip_down=0.0):
        """lying object: tip straight down onto the object centre (fingers straddle it across the radial line)."""
        p = math.pi / 2
        grasp = np.asarray(center, float) - np.array([0, 0, tip_down])
        pre = grasp + np.array([0, 0, pregrasp])
        qg = self.ik(grasp, p, near)
        qp = self.ik(pre, p, near) if qg is not None else None
        if qg is None or qp is None:
            return None
        return dict(style="top", pitch=p, dir=np.array([0, 0, -1.0]), grasp=grasp, pre=pre, q_grasp=qg, q_pre=qp,
                    yaw=self.bearing(center[:2]))

    # ---------------------------------------------------------------- trajectories (points, times from start)
    @staticmethod
    def joint_move(q0, q1, vmax, dt=0.1, tmin=0.8):
        """minimum-jerk joint-space move; peak joint speed = vmax."""
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        T = max(tmin, 1.875 * float(np.max(np.abs(q1 - q0))) / vmax)
        n = max(2, int(math.ceil(T / dt)))
        times = [T * k / n for k in range(1, n + 1)]
        return [q0 + (q1 - q0) * min_jerk(t / T) for t in times], times

    def line_move(self, p0, p1, pitch, speed, near, dt=0.1, tmin=0.6, vmax=None):
        """straight tip line with a fixed pitch, minimum-jerk along the line. None if a point has no IK.
        vmax: slow the whole line down so no joint segment exceeds it (rad/s)."""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        T = max(tmin, 1.875 * float(np.linalg.norm(p1 - p0)) / speed)
        n = max(2, int(math.ceil(T / dt)))
        pts, times, prev = [], [], np.asarray(near, float)
        for k in range(1, n + 1):
            q = self.ik(p0 + (p1 - p0) * min_jerk(k / n), pitch, prev)
            if q is None:
                return None
            pts.append(q)
            times.append(T * k / n)
            prev = q
        if vmax:
            q_all = [np.asarray(near, float)] + pts
            t_all = [0.0] + times
            worst = max(float(np.max(np.abs(q_all[i + 1] - q_all[i]))) / (t_all[i + 1] - t_all[i])
                        for i in range(len(pts)))
            if worst > 0.95 * vmax:
                k = worst / (0.95 * vmax)
                times = [t * k for t in times]
        return pts, times

    @staticmethod
    def chain(*moves, pause=0.0):
        """concatenate (points, times) segments into one trajectory, optional pause between them."""
        pts, times, t0 = [], [], 0.0
        for m in moves:
            p, t = m
            if pts and pause > 0:
                pts.append(pts[-1])
                times.append(t0 + pause)
                t0 += pause
            pts += list(p)
            times += [t0 + x for x in t]
            t0 = times[-1]
        return pts, times
