"""Calibration poses around a start pose, and slow joint-space moves between them."""
from __future__ import annotations

import numpy as np

from . import se3
from .kin import Chain

# (tilt about flange x deg, tilt about flange y deg, spin about flange z deg, shift in base frame m)
DEFAULT_SET = [
    (20, 0, 0, (0, 0, 0)), (-20, 0, 0, (0, 0, 0)), (0, 20, 0, (0, 0, 0)), (0, -20, 0, (0, 0, 0)),
    (15, 15, 0, (0, 0, 0)), (-15, 15, 0, (0, 0, 0)), (15, -15, 0, (0, 0, 0)), (-15, -15, 0, (0, 0, 0)),
    (0, 0, 45, (0, 0, 0)), (0, 0, -45, (0, 0, 0)), (15, 0, 45, (0, 0, 0)), (0, -15, -45, (0, 0, 0)),
    (10, 10, 30, (0.06, 0, 0)), (-10, 10, -30, (-0.06, 0, 0)), (10, -10, 0, (0, 0.08, 0)),
    (-10, -10, 0, (0, -0.08, 0)), (12, 0, -20, (0, 0, 0.06)), (0, 12, 20, (0, 0, -0.04)),
]

# points whose Cartesian speed is limited (T1 monitors 250 mm/s; we stay well below)
SPEED_LINKS = ("lbr_link_4", "lbr_link_6", "lbr_link_ee")


def plan_poses(chain: Chain, q0, pivot_in_flange=(0.0, 0.0, 0.05), pose_set=DEFAULT_SET,
               margin_deg: float = 8.0, max_joint_change: float = 0.9, min_dz: float = -0.08,
               visible=None, scales=(1.0, 0.7, 0.5)):
    """-> (list of dict(q, label)), list of rejected dict). The start pose q0 is the first sample.
    visible: optional callable q -> dict(ok, why) (calib.visibility.Visibility.check). With it, a pose where the
    camera would not see the whole board is tried again with its tilt, spin and shift scaled down (scales), and
    rejected only if none of them is visible."""
    q0 = np.asarray(q0, float)
    F0 = chain.fk(q0)
    P0 = F0 @ se3.make_T(np.eye(3), pivot_in_flange)
    margin = np.radians(margin_deg)
    accepted = [dict(q=q0.copy(), label="start")]
    rejected = []
    for (ax0, ay0, az0, shift0) in pose_set:
        label0 = f"tilt x{ax0:+d} y{ay0:+d} spin {az0:+d} shift {tuple(round(s, 2) for s in shift0)}"
        why = None
        for k in (scales if visible is not None else (1.0,)):
            ax, ay, az = ax0 * k, ay0 * k, az0 * k
            shift = tuple(s * k for s in shift0)
            Rd = se3.rot_x(np.radians(ax)) @ se3.rot_y(np.radians(ay)) @ se3.rot_z(np.radians(az))
            P = se3.make_T(np.eye(3), shift) @ P0 @ se3.make_T(Rd, [0, 0, 0])
            F = P @ se3.make_T(np.eye(3), -np.asarray(pivot_in_flange, float))
            label = label0 if k == 1.0 else f"tilt x{ax:+.0f} y{ay:+.0f} spin {az:+.0f} shift " \
                f"{tuple(round(s, 3) for s in shift)} ({k:g} x {label0.split(' shift')[0]})"
            best = None
            for seed in (q0, accepted[-1]["q"]):
                q, ok, pe, re = chain.ik(F, seed, q_rest=q0, margin_rad=margin)
                if ok and (best is None or np.max(np.abs(q - q0)) < np.max(np.abs(best - q0))):
                    best = q
            why = None
            if best is None:
                why = "no IK solution inside the joint-limit margin"
            elif np.max(np.abs(best - q0)) > max_joint_change:
                why = f"joint change {np.max(np.abs(best - q0)):.2f} rad > {max_joint_change}"
            elif chain.fk(best)[2, 3] < F0[2, 3] + min_dz:
                why = "flange would go more than %.0f cm below the start" % (-min_dz * 100)
            elif visible is not None:
                v = visible(best)
                if not v["ok"]:
                    why = v["why"]
            if why is None:
                accepted.append(dict(q=best, label=label))
                break
        if why:
            rejected.append(dict(label=label0, reason=why))
    # visit order: nearest neighbour in joint space from the start, then back to the start
    order, rest = [accepted[0]], accepted[1:]
    while rest:
        k = int(np.argmin([np.max(np.abs(a["q"] - order[-1]["q"])) for a in rest]))
        order.append(rest.pop(k))
    return order, rejected


def move_duration(chain: Chain, qa, qb, vmax_joint: float = 0.2, vmax_point: float = 0.15,
                  links=SPEED_LINKS, min_s: float = 1.0) -> float:
    """Duration of a cosine-profile move qa->qb so that joints <= vmax_joint and links <= vmax_point."""
    qa, qb = np.asarray(qa, float), np.asarray(qb, float)
    dq = qb - qa
    T = np.pi / 2 * np.max(np.abs(dq)) / vmax_joint
    # path length speed: peak ds/dt = pi/(2T) for s(t) = (1 - cos(pi t / T)) / 2
    s = np.linspace(0, 1, 41)
    pts = np.array([[chain.links(qa + si * dq)[ln][:3, 3] for ln in links] for si in s])
    dp_ds = np.max(np.linalg.norm(np.diff(pts, axis=0), axis=2) / np.diff(s)[:, None])
    T = max(T, np.pi / 2 * dp_ds / vmax_point, min_s)
    return float(T)


def cosine_point(qa, qb, t: float, T: float):
    s = 0.5 * (1 - np.cos(np.pi * np.clip(t / T, 0.0, 1.0)))
    return np.asarray(qa, float) + s * (np.asarray(qb, float) - np.asarray(qa, float))
