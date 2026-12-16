"""Forward/inverse kinematics of a serial chain read from a URDF (the lbr-stack iiwa7 model)."""
from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import se3

DEFAULT_URDF = Path(__file__).resolve().parents[1] / "config" / "iiwa7_lbr_stack.urdf"
BASE, TIP = "lbr_link_0", "lbr_link_ee"


@dataclass
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    T_origin: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float
    velocity: float


class Chain:
    def __init__(self, urdf_text: str, base: str = BASE, tip: str = TIP):
        root = ET.fromstring(urdf_text)
        by_child = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            a = j.find("axis")
            axis = np.array([float(v) for v in (a.get("xyz") if a is not None else "1 0 0").split()])
            lim = j.find("limit")
            lo = float(lim.get("lower", -np.pi)) if lim is not None else -np.pi
            hi = float(lim.get("upper", np.pi)) if lim is not None else np.pi
            vel = float(lim.get("velocity", 1.0)) if lim is not None else 1.0
            by_child[j.find("child").get("link")] = Joint(
                j.get("name"), j.get("type"), j.find("parent").get("link"), j.find("child").get("link"),
                se3.make_T(se3.rpy_to_R(*rpy), xyz), axis / np.linalg.norm(axis), lo, hi, vel)
        chain, link = [], tip
        while link != base:
            if link not in by_child:
                raise ValueError(f"no joint chain from {base} to {tip}")
            chain.append(by_child[link])
            link = by_child[link].parent
        self.joints = chain[::-1]
        self.movable = [j for j in self.joints if j.kind in ("revolute", "continuous")]
        self.names = [j.name for j in self.movable]
        self.lower = np.array([j.lower for j in self.movable])
        self.upper = np.array([j.upper for j in self.movable])
        self.vmax = np.array([j.velocity for j in self.movable])
        self.base, self.tip = base, tip

    @staticmethod
    def load(path=DEFAULT_URDF) -> "Chain":
        return Chain(Path(path).read_text())

    def links(self, q) -> dict:
        """Pose of every link frame on the chain in the base frame."""
        q = np.asarray(q, float)
        T = np.eye(4)
        out = {self.base: T.copy()}
        i = 0
        for j in self.joints:
            T = T @ j.T_origin
            if j.kind in ("revolute", "continuous"):
                T = T @ se3.make_T(se3.rotvec_to_R(j.axis * q[i]), [0, 0, 0])
                i += 1
            out[j.child] = T.copy()
        return out

    def fk(self, q) -> np.ndarray:
        return self.links(q)[self.tip]

    def jacobian(self, q, point_in_tip=(0, 0, 0)) -> np.ndarray:
        """6x n geometric Jacobian of a point fixed in the tip frame (rows: v, w) in the base frame."""
        q = np.asarray(q, float)
        T = np.eye(4)
        axes, origins = [], []
        i = 0
        for j in self.joints:
            T = T @ j.T_origin
            if j.kind in ("revolute", "continuous"):
                axes.append(T[:3, :3] @ j.axis)
                origins.append(T[:3, 3].copy())
                T = T @ se3.make_T(se3.rotvec_to_R(j.axis * q[i]), [0, 0, 0])
                i += 1
        p = (T @ np.r_[np.asarray(point_in_tip, float), 1.0])[:3]
        J = np.zeros((6, len(axes)))
        for k, (z, o) in enumerate(zip(axes, origins)):
            J[:3, k] = np.cross(z, p - o)
            J[3:, k] = z
        return J

    def ik(self, T_target: np.ndarray, q_init, q_rest=None, iters: int = 300, tol_m: float = 1e-5,
           tol_rad: float = 1e-5, damping: float = 0.02, rest_gain: float = 0.05, margin_rad: float = 0.0):
        """Damped least squares with a null-space pull toward q_rest. -> (q, ok, pos_err_m, rot_err_rad)."""
        q = np.array(q_init, float)
        q_rest = q.copy() if q_rest is None else np.asarray(q_rest, float)
        lo, hi = self.lower + margin_rad, self.upper - margin_rad
        for _ in range(iters):
            T = self.fk(q)
            e_p = T_target[:3, 3] - T[:3, 3]
            e_r = se3.R_to_rotvec(T_target[:3, :3] @ T[:3, :3].T)
            if np.linalg.norm(e_p) < tol_m and np.linalg.norm(e_r) < tol_rad:
                break
            J = self.jacobian(q)
            e = np.r_[e_p, e_r]
            JJt = J @ J.T + damping ** 2 * np.eye(6)
            J_pinv = J.T @ np.linalg.inv(JJt)
            dq = J_pinv @ e + (np.eye(len(q)) - J_pinv @ J) @ (rest_gain * (q_rest - q))
            step = np.max(np.abs(dq))
            if step > 0.2:
                dq *= 0.2 / step
            q = np.clip(q + dq, lo, hi)
        T = self.fk(q)
        pe = float(np.linalg.norm(T_target[:3, 3] - T[:3, 3]))
        re = float(np.linalg.norm(se3.R_to_rotvec(T_target[:3, :3] @ T[:3, :3].T)))
        return q, (pe < 1e-4 and re < 1e-3), pe, re
