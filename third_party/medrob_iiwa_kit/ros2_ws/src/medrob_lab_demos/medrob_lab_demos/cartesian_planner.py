"""Large-range Cartesian moves of the TCP that keep the iiwa 7 away from joint limits and singular configurations.

The twin's own Cartesian planner uses PyBullet's IK, which ignores the 7th degree of freedom: long lines make A1 and A3
swing in opposite directions and can drift towards a limit. Here the line is followed with resolved-rate IK

    dq = J# dx + (I - J# J) * dq_null,

where the null-space term pulls every joint towards the middle of its range and towards the start posture, so the
redundancy is spent on staying comfortable. Every sample of the path is checked:

    joint margin   >= min_margin_deg  (distance to the robot's own joint limits)
    sigma_pos      >= min_sigma_pos   (smallest singular value of the 3x7 position Jacobian, m/rad)
    sigma_full     >= min_sigma_full  (smallest singular value of the 6x7 Jacobian, rotation rows scaled by 0.3 m)

and the TCP must stay on the line (max_line_dev_mm). The result is a time-parameterised joint trajectory (cosine
profile, joint speed and acceleration below the mirror's limits) for the twin's FollowJointTrajectory action; the
mirror makes the real robot follow it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

LIMITS_DEG = np.array([170, 120, 170, 120, 170, 120, 175], float)     # iiwa 7 R800


def _rotvec(R: np.ndarray) -> np.ndarray:
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if math.pi - a < 1e-6:                                   # 180 deg: axis from the symmetric part
        M = (R + np.eye(3)) / 2
        k = int(np.argmax(np.diag(M)))
        ax = M[:, k] / math.sqrt(max(M[k, k], 1e-12))
        return ax * a
    return w / (2 * math.sin(a)) * a


def _quat_to_R(q) -> np.ndarray:
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _R_to_quat(R) -> list:
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
        elif i == 1:
            s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
        else:
            s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.asarray(q)
    return list(q / np.linalg.norm(q))


def _axis_angle_R(axis, angle) -> np.ndarray:
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


@dataclass
class Limits:
    min_margin_deg: float = 15.0
    min_sigma_pos: float = 0.06
    min_sigma_full: float = 0.05
    max_line_dev_mm: float = 1.0
    v_tcp: float = 0.05              # m/s along the line (cruise)
    w_tcp: float = 0.25              # rad/s of the tool orientation
    v_joint: float = 0.18            # rad/s per joint (mirror: 0.25)
    a_joint: float = 0.35            # rad/s^2 per joint (mirror: 0.5)
    step_m: float = 0.002            # path sample spacing
    rot_scale_m: float = 0.3         # length that makes rotation rows comparable with position rows


@dataclass
class Plan:
    ok: bool
    message: str
    times: list = field(default_factory=list)
    positions: list = field(default_factory=list)
    stats: dict = field(default_factory=dict)


class SafeCartesianPlanner:
    def __init__(self, kin, limits: Limits | None = None):
        self.kin = kin
        self.L = limits or Limits()
        self.upper = np.radians(LIMITS_DEG)
        self.lower = -self.upper

    # ------------------------------------------------------------------ kinematics
    def fk(self, q):
        xyz, quat = self.kin.fk(list(map(float, q)))
        return np.asarray(xyz, float), _quat_to_R(quat)

    def jacobian(self, q):
        """Geometric Jacobian of the TCP (rows: linear, angular; base frame) from PyBullet's calculateJacobian, on
        the twin's own model: exact, no finite differences. The finite-difference version is noisy in the rotation
        rows (σ near a singular configuration jitters by ~3e-4), which made "getting worse" checks flicker."""
        kin = self.kin
        if getattr(kin, "client", None) is None or not hasattr(kin, "dof_order"):
            return self.jacobian_fd(q)
        import pybullet as pb
        qq = list(map(float, q))
        kin._set_q(qq)
        st = pb.getLinkState(kin.robot, kin.ee_link, computeForwardKinematics=True, physicsClientId=kin.client)
        local = _quat_to_R(st[1]).T @ (np.asarray(st[4], float) - np.asarray(st[0], float))   # link frame in COM frame
        qb = kin._bullet_order(qq)
        zeros = [0.0] * len(qb)
        Jl, Ja = pb.calculateJacobian(kin.robot, kin.ee_link, local.tolist(), qb, zeros, zeros,
                                      physicsClientId=kin.client)
        return np.vstack([np.asarray(Jl, float), np.asarray(Ja, float)])[:, kin.dof_order]

    def jacobian_fd(self, q, eps=1e-4):
        """Central differences of the FK (fallback and cross-check). eps = 1e-4 rad: PyBullet's link orientation is
        not precise enough for smaller steps (with 1e-6 the rotation rows came out as noise)."""
        J = np.zeros((6, 7))
        for i in range(7):
            qa, qb = np.array(q, float), np.array(q, float)
            qa[i] += eps
            qb[i] -= eps
            pa, Ra = self.fk(qa)
            pb, Rb = self.fk(qb)
            J[:3, i] = (pa - pb) / (2 * eps)
            S = Ra @ Rb.T
            J[3:, i] = 0.5 * np.array([S[2, 1] - S[1, 2], S[0, 2] - S[2, 0], S[1, 0] - S[0, 1]]) / (2 * eps)
        return J

    def metrics(self, q, J=None):
        q = np.asarray(q, float)
        J = self.jacobian(q) if J is None else J
        margin = np.degrees(np.minimum(self.upper - q, q - self.lower))
        s_pos = float(np.linalg.svd(J[:3], compute_uv=False)[-1])
        Js = J.copy()
        Js[3:] *= self.L.rot_scale_m
        s_full = float(np.linalg.svd(Js, compute_uv=False)[-1])
        return dict(margin_deg=margin, min_margin_deg=float(margin.min()), worst_joint=int(np.argmin(margin)) + 1,
                    sigma_pos=s_pos, sigma_full=s_full)

    def _check(self, m):
        L = self.L
        if m["min_margin_deg"] < L.min_margin_deg:
            return f"A{m['worst_joint']} would come within {m['min_margin_deg']:.1f}° of its limit (needs {L.min_margin_deg:.0f}°)"
        if m["sigma_pos"] < L.min_sigma_pos:
            return f"the arm would come close to a singular configuration (position σmin {m['sigma_pos']:.3f} < {L.min_sigma_pos})"
        if m["sigma_full"] < L.min_sigma_full:
            return f"the wrist would come close to a singular configuration (σmin {m['sigma_full']:.3f} < {L.min_sigma_full})"
        return None

    # ------------------------------------------------------------------ IK step with null-space comfort
    def _null_target(self, q, q_start):
        mid_pull = -(q - 0.0) / (self.upper ** 2) * 0.6          # joint centring (iiwa limits are symmetric)
        start_pull = -(q - q_start) * 0.4                        # keep the posture the operator chose
        return mid_pull + start_pull

    def _ik_step(self, q, p_goal, R_goal, q_start, iters=3):
        for _ in range(iters):
            p, R = self.fk(q)
            e = np.concatenate([p_goal - p, _rotvec(R_goal @ R.T)])
            J = self.jacobian(q)
            lam = 1e-4
            Jt = J.T
            Jpinv = Jt @ np.linalg.inv(J @ Jt + lam * np.eye(6))
            null = (np.eye(7) - Jpinv @ J) @ self._null_target(q, q_start)
            dq = Jpinv @ e + 0.05 * null
            n = np.max(np.abs(dq))
            if n > 0.05:
                dq *= 0.05 / n
            q = q + dq
            if np.linalg.norm(e[:3]) < 2e-5 and np.linalg.norm(e[3:]) < 2e-4:
                break
        return q, J

    # ------------------------------------------------------------------ planning
    def plan_move(self, q_start, d_xyz=(0, 0, 0), d_rpy_tool=(0, 0, 0), q_armed=None, box_rad=None,
                  posture_only=False) -> Plan:
        """Straight TCP line by d_xyz (m, robot base frame) with a rotation d_rpy_tool (rad, about the tool's own
        x, y, z axes, interpolated together with the line). posture_only: keep the TCP fixed and move the joints
        towards the middle of their ranges (null space only)."""
        L = self.L
        q0 = np.asarray(q_start, float)
        p0, R0 = self.fk(q0)
        m0 = self.metrics(q0)
        why = self._check(m0)
        if why and not posture_only:
            return Plan(False, f"the start pose is already too close: {why}. Use 'Centre joints' first.", stats=dict(start=m0))
        d = np.asarray(d_xyz, float)
        Rrel = (_axis_angle_R([1, 0, 0], d_rpy_tool[0]) @ _axis_angle_R([0, 1, 0], d_rpy_tool[1])
                @ _axis_angle_R([0, 0, 1], d_rpy_tool[2]))
        rv = _rotvec(Rrel)
        length, angle = float(np.linalg.norm(d)), float(np.linalg.norm(rv))
        if posture_only:
            n = 120
        else:
            n = max(2, int(math.ceil(max(length / L.step_m, angle / math.radians(0.5)))))
            if length < 1e-4 and angle < 1e-4:
                return Plan(False, "nothing to do: the move is zero")
        qs, worst = [q0.copy()], dict(min_margin_deg=m0["min_margin_deg"], sigma_pos=m0["sigma_pos"],
                                      sigma_full=m0["sigma_full"], line_dev_mm=0.0)
        q = q0.copy()
        for k in range(1, n + 1):
            u = k / n
            p_goal = p0 + u * d
            R_goal = R0 @ _axis_angle_R(rv / angle, u * angle) if angle > 1e-9 else R0
            if posture_only:          # pure null-space motion: pull harder towards the middle, keep the TCP
                p, R = self.fk(q)
                J = self.jacobian(q)
                Jpinv = J.T @ np.linalg.inv(J @ J.T + 1e-4 * np.eye(6))
                e = np.concatenate([p0 - p, _rotvec(R0 @ R.T)])
                dq = Jpinv @ e + (np.eye(7) - Jpinv @ J) @ (-(q / (self.upper ** 2)) * 0.15)
                q = q + np.clip(dq, -0.01, 0.01)
            else:
                q, J = self._ik_step(q, p_goal, R_goal, q0)
            m = self.metrics(q, J)
            p, R = self.fk(q)
            dev = float(np.linalg.norm((p - p0) - np.dot(p - p0, d / length) * d / length)) * 1000 if length > 1e-6 \
                else float(np.linalg.norm(p - p0)) * 1000
            worst["min_margin_deg"] = min(worst["min_margin_deg"], m["min_margin_deg"])
            worst["sigma_pos"] = min(worst["sigma_pos"], m["sigma_pos"])
            worst["sigma_full"] = min(worst["sigma_full"], m["sigma_full"])
            worst["line_dev_mm"] = max(worst["line_dev_mm"], dev)
            why = self._check(m)
            if why:
                return Plan(False, f"refused at {100 * u:.0f}% of the move: {why}", stats=dict(worst=worst, start=m0))
            if dev > L.max_line_dev_mm and not posture_only:
                return Plan(False, f"refused at {100 * u:.0f}%: the TCP would leave the line by {dev:.1f} mm",
                            stats=dict(worst=worst, start=m0))
            qs.append(q.copy())
        Q = np.array(qs)
        if q_armed is not None and box_rad is not None:
            dev = np.max(np.abs(Q - np.asarray(q_armed)), axis=0)
            j = int(np.argmax(dev))
            if dev[j] > box_rad - math.radians(3):
                return Plan(False, f"A{j + 1} would move {math.degrees(dev[j]):.1f}° from the armed pose; the mirror "
                                   f"allows {math.degrees(box_rad):.0f}° (3° margin). Re-arm closer, or use the wide mirror",
                            stats=dict(worst=worst, start=m0))
        times, pos = self._time_parameterise(Q, length, angle)
        p_end, R_end = self.fk(Q[-1])
        stats = dict(worst=worst, start=m0, end=self.metrics(Q[-1]), duration_s=times[-1],
                     max_joint_change_deg=float(np.degrees(np.max(np.abs(Q - q0)))),
                     end_error_mm=float(np.linalg.norm(p_end - (p0 + d)) * 1000), samples=len(Q))
        return Plan(True, "ok", times, pos, stats)

    def _time_parameterise(self, Q, length, angle):
        """Cosine profile s(t) over the whole path; duration grows until joint speed and acceleration fit."""
        L = self.L
        seg = np.abs(np.diff(Q, axis=0))
        cum = np.concatenate([[0.0], np.cumsum(np.max(seg, axis=1))])        # path parameter: max joint travel
        total_q = cum[-1]
        T = max(1.0, math.pi / 2 * max(length / L.v_tcp, angle / L.w_tcp, total_q / L.v_joint))
        for _ in range(30):
            t = np.linspace(0, T, max(int(T * 50), 10) + 1)
            s = 0.5 * (1 - np.cos(np.pi * t / T))
            idx = s * (len(Q) - 1)
            lo = np.floor(idx).astype(int).clip(0, len(Q) - 1)
            hi = np.minimum(lo + 1, len(Q) - 1)
            f = (idx - lo)[:, None]
            P = Q[lo] * (1 - f) + Q[hi] * f
            v = np.diff(P, axis=0) / np.diff(t)[:, None]
            a = np.diff(v, axis=0) / np.diff(t[1:])[:, None]
            if np.abs(v).max() <= L.v_joint * 1.02 and np.abs(a).max() <= L.a_joint * 1.05:
                break
            T *= 1.15
        return t.tolist(), P.tolist()
