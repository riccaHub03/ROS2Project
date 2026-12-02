"""Filter and limit chain that turns a simulated joint trajectory into safe robot joint commands.

Pure Python + numpy (no ROS), so it can be unit-tested and reused on another machine.

Per control tick (dt = 1 / rate_hz) the chain is:

    sim joints --(absolute: as is | relative: robot_anchor + sim - sim_anchor)--> raw goal
    raw goal --clamp to the box around the armed pose and to the joint limits minus a margin--> goal
    goal --first-order low-pass (tau)--> smoothed goal
    smoothed goal --P tracking, |v| <= v_max, braking-distance bound, |dv| <= a_max dt--> command

Velocity and acceleration are scaled as whole vectors (one factor for all joints), so a joint-space motion keeps
its direction when a limit is reached instead of being distorted joint by joint.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

JOINT_NAMES = [f"lbr_A{i}" for i in range(1, 8)]

# KUKA LBR iiwa 7 R800, from lbr-stack lbr_description/urdf/iiwa7/joint_limits.yaml (degrees, degrees per second).
IIWA7_LOWER_DEG = np.array([-170., -120., -170., -120., -170., -120., -175.])
IIWA7_UPPER_DEG = -IIWA7_LOWER_DEG
IIWA7_VEL_DEG = np.array([98., 98., 100., 130., 140., 180., 180.])

# Standard DH (a, alpha, d) of the iiwa 7 R800: shoulder 0.34 m, upper arm 0.40 m, forearm 0.40 m, flange 0.126 m.
# Only used to bound the Cartesian speed of the elbow, wrist and flange (speed magnitudes do not depend on the
# sign convention of the joint axes).
IIWA7_DH = [(0.0, -math.pi / 2, 0.34), (0.0, math.pi / 2, 0.0), (0.0, math.pi / 2, 0.40), (0.0, -math.pi / 2, 0.0),
            (0.0, -math.pi / 2, 0.40), (0.0, math.pi / 2, 0.0), (0.0, 0.0, 0.126)]


def iiwa7_points(q: np.ndarray, tool_length: float = 0.0) -> np.ndarray:
    """Positions (3x3, metres, base frame) of the elbow (A4), the wrist (A6) and the flange or tool tip."""
    T = np.eye(4)
    pts = []
    for i, (a, alpha, d) in enumerate(IIWA7_DH):
        ct, st, ca, sa = math.cos(q[i]), math.sin(q[i]), math.cos(alpha), math.sin(alpha)
        T = T @ np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st],
                          [0.0, sa, ca, d], [0.0, 0.0, 0.0, 1.0]])
        if i in (2, 4):
            pts.append(T[:3, 3].copy())
    pts.append(T[:3, 3] + T[:3, 2] * tool_length)
    return np.array(pts)


@dataclass
class MirrorLimits:
    rate_hz: float = 100.0            # command rate; must match the lbr-stack controller manager update_rate
    lowpass_tau: float = 0.2          # s, first-order low-pass on the goal
    track_gain: float = 10.0          # 1/s, proportional tracking of the smoothed goal
    max_vel: float = 0.25             # rad/s per joint (iiwa 7 allows 1.71-3.14 rad/s)
    max_acc: float = 0.5              # rad/s^2 per joint
    box: float = 0.35                 # rad, max |q - q_armed| per joint (amplitude limit)
    limit_margin_deg: float = 5.0     # stay this far inside the robot's own joint limits
    stale_input_s: float = 0.2        # no fresh sim state for this long -> hold (decelerate to a stop)
    max_track_err: float = 0.1        # rad, |command - measured| above this -> disarm
    align_tol: float = 0.05           # rad, absolute mode arms only if |sim - robot| is below this for every joint
    max_tcp_speed: float = 0.2        # m/s for elbow, wrist and flange (T1 monitors 0.25 m/s; stay below it)
    tool_length: float = 0.0          # m beyond the flange along its z axis (e.g. a gripper TCP)
    lower: np.ndarray = field(default_factory=lambda: np.deg2rad(IIWA7_LOWER_DEG))
    upper: np.ndarray = field(default_factory=lambda: np.deg2rad(IIWA7_UPPER_DEG))

    def validate(self) -> None:
        values = dict(rate_hz=self.rate_hz, lowpass_tau=self.lowpass_tau, track_gain=self.track_gain,
                      max_vel=self.max_vel, max_acc=self.max_acc, box=self.box, stale_input_s=self.stale_input_s,
                      max_track_err=self.max_track_err, align_tol=self.align_tol, max_tcp_speed=self.max_tcp_speed)
        for name, value in values.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be a positive finite number, got {value}")
        if not 0.0 <= self.limit_margin_deg < 30.0:
            raise ValueError("limit_margin_deg must be in [0, 30)")
        if self.max_vel > 1.0 or self.max_acc > 5.0 or self.box > 1.6 or self.max_tcp_speed > 1.0:
            raise ValueError("max_vel <= 1.0 rad/s, max_acc <= 5.0 rad/s^2, box <= 1.6 rad, max_tcp_speed <= 1 m/s")
        if not 0.0 <= self.tool_length <= 0.5:
            raise ValueError("tool_length must be in [0, 0.5] m")

    @property
    def dt(self) -> float:
        return 1.0 / self.rate_hz

    @property
    def safe_lower(self) -> np.ndarray:
        return self.lower + np.deg2rad(self.limit_margin_deg)

    @property
    def safe_upper(self) -> np.ndarray:
        return self.upper - np.deg2rad(self.limit_margin_deg)


@dataclass
class TickResult:
    command: np.ndarray
    velocity: np.ndarray
    goal: np.ndarray
    clamped: bool          # the raw goal was cut by the box or the joint limits
    vel_limited: bool
    acc_limited: bool
    tcp_limited: bool      # joint velocity scaled down so elbow/wrist/flange stay below max_tcp_speed
    holding: bool          # input stale, decelerating to a stop


class MirrorFilter:
    """Stateful filter; call arm() with the measured robot pose, then tick() once per control period."""

    def __init__(self, limits: MirrorLimits, mode: str = "absolute"):
        limits.validate()
        if mode not in ("absolute", "relative"):
            raise ValueError("mode must be 'absolute' or 'relative'")
        self.lim = limits
        self.mode = mode
        self.armed = False
        self.q_cmd = np.zeros(7)
        self.v_cmd = np.zeros(7)
        self.q_smooth = np.zeros(7)
        self.q_armed = np.zeros(7)
        self.sim_anchor = np.zeros(7)

    def arm(self, q_robot: np.ndarray, q_sim: np.ndarray) -> None:
        q_robot = np.asarray(q_robot, dtype=float)
        q_sim = np.asarray(q_sim, dtype=float)
        if q_robot.shape != (7,) or q_sim.shape != (7,) or not (np.all(np.isfinite(q_robot))
                                                                and np.all(np.isfinite(q_sim))):
            raise ValueError("arm() needs two finite 7-vectors")
        if np.any(q_robot < self.lim.safe_lower) or np.any(q_robot > self.lim.safe_upper):
            raise ValueError("the robot is within limit_margin_deg of a joint limit; move it away first")
        if self.mode == "absolute":
            gap = np.abs(q_sim - q_robot)
            if np.any(gap > self.lim.align_tol):
                worst = int(np.argmax(gap))
                raise ValueError(f"twin not aligned: A{worst + 1} differs by {math.degrees(gap[worst]):.1f} deg "
                                 f"(> {math.degrees(self.lim.align_tol):.1f}); align the simulation first")
        self.q_cmd = q_robot.copy()
        self.v_cmd = np.zeros(7)
        self.q_armed = q_robot.copy()
        self.sim_anchor = q_sim.copy()
        self.q_smooth = self._clamp(self._raw_goal(q_sim))[0]
        self.armed = True

    def disarm(self) -> None:
        self.armed = False
        self.v_cmd = np.zeros(7)

    def _raw_goal(self, q_sim: np.ndarray) -> np.ndarray:
        if self.mode == "absolute":
            return np.asarray(q_sim, dtype=float).copy()
        return self.q_armed + (np.asarray(q_sim, dtype=float) - self.sim_anchor)

    def _clamp(self, goal: np.ndarray) -> tuple[np.ndarray, bool]:
        lo = np.maximum(self.q_armed - self.lim.box, self.lim.safe_lower)
        hi = np.minimum(self.q_armed + self.lim.box, self.lim.safe_upper)
        clamped = np.clip(goal, lo, hi)
        return clamped, bool(np.any(np.abs(clamped - goal) > 1e-12))

    def tick(self, q_sim: np.ndarray | None, dt: float | None = None) -> TickResult:
        """One control period. q_sim=None means the simulation input is stale: decelerate to a stop.

        dt is the measured time since the previous tick (capped at 2 nominal periods), so the velocity and
        acceleration limits hold in wall-clock time even when the timer jitters; None uses the nominal period.
        """
        if not self.armed:
            raise RuntimeError("tick() called while disarmed")
        lim = self.lim
        dt = lim.dt if dt is None or not math.isfinite(dt) else min(max(dt, 1e-4), 2.0 * lim.dt)
        holding = q_sim is None or not np.all(np.isfinite(q_sim))
        if holding:
            goal, clamped = self.q_cmd.copy(), False
            target = goal
        else:
            goal, clamped = self._clamp(self._raw_goal(q_sim))
            alpha = dt / (lim.lowpass_tau + dt)
            self.q_smooth = self.q_smooth + alpha * (goal - self.q_smooth)
            target = self.q_smooth

        err = target - self.q_cmd
        if holding:
            v_des = np.zeros(7)
        else:
            # P tracking, then a braking bound so the joint can stop at the target with max_acc.
            v_des = lim.track_gain * err
            brake = np.sqrt(2.0 * lim.max_acc * np.abs(err))
            v_des = np.sign(v_des) * np.minimum(np.abs(v_des), brake)
        vel_limited = False
        peak = float(np.max(np.abs(v_des)))
        if peak > lim.max_vel:
            v_des *= lim.max_vel / peak
            vel_limited = True

        dv = v_des - self.v_cmd
        acc_limited = False
        peak_dv = float(np.max(np.abs(dv)))
        if peak_dv > lim.max_acc * dt:
            dv *= lim.max_acc * dt / peak_dv
            acc_limited = True
        self.v_cmd = self.v_cmd + dv
        q_next = self.q_cmd + self.v_cmd * dt

        # Cartesian speed cap on the elbow, wrist and flange (same scale for all joints, keeps the direction).
        tcp_limited = False
        moved = iiwa7_points(q_next, lim.tool_length) - iiwa7_points(self.q_cmd, lim.tool_length)
        speed = float(np.max(np.linalg.norm(moved, axis=1))) / dt
        if speed > lim.max_tcp_speed:
            self.v_cmd *= lim.max_tcp_speed / speed
            q_next = self.q_cmd + self.v_cmd * dt
            tcp_limited = True

        # Hard clamp as the last line (should only touch numerical overshoot): stop any joint that hits it.
        lo = np.maximum(self.q_armed - lim.box, lim.safe_lower)
        hi = np.minimum(self.q_armed + lim.box, lim.safe_upper)
        hit = (q_next < lo) | (q_next > hi)
        if np.any(hit):
            q_next = np.clip(q_next, lo, hi)
            self.v_cmd[hit] = 0.0
        self.q_cmd = q_next
        return TickResult(self.q_cmd.copy(), self.v_cmd.copy(), goal, clamped, vel_limited, acc_limited,
                          tcp_limited, holding)

    def tracking_error(self, q_measured: np.ndarray) -> float:
        return float(np.max(np.abs(self.q_cmd - np.asarray(q_measured, dtype=float))))
