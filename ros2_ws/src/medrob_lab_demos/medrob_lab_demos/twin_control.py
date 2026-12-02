"""Joint jogs, Cartesian jogs and programs for the PyBullet twin that the mirror follows.

The twin's own interface does the motion: /lbr_tutorial/joint_goal (one joint goal), /lbr_tutorial/pose_goal (a straight
line to one TCP pose) and /lbr_tutorial/cartesian_path (straight lines through up to 100 poses, 0.04 m/s), all in the
twin's sim domain; /lbr_tutorial/cancel stops it. The real robot follows the twin through sim_to_real_mirror, which
keeps it within its box (default ±0.35 rad of the armed pose). Every command is therefore planned here first with the
twin's own kinematics and planner (lbr_pybullet_tutorial), and refused if any joint would leave the box minus a margin:
inside the box the robot follows the twin's straight lines; at the box it would be clamped off the line.

Programs are JSON files (programs/ next to ros2_ws/):
  {"name": ..., "description": ..., "type": "cartesian_line", "axis": "x" | "y" | "z" | [dx, dy, dz],
   "amplitude_mm": 30, "cycles": 3}                            # start -> +a -> -a -> ... -> start, robot base frame
  {"type": "cartesian_waypoints", "offsets_mm": [[dx, dy, dz], ...], "repeat": 1}   # relative to the start, then back
  {"type": "joint_sequence", "offsets_deg": [[a1, ..., a7], ...], "repeat": 1}       # relative to the start, then back

CLI (headless, for tests or without the window): ros2 run medrob_lab_demos twin_program PROGRAM [--sim-domain 87]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

TEACHING_DIR = Path(__file__).resolve().parents[4]
PROGRAM_DIR = TEACHING_DIR / "programs"
DEFAULT_TWIN_PROJECT = TEACHING_DIR / "twin" / "iiwa7_twin_project.json"
DEFAULT_TWIN_WS = Path(os.environ.get("LBR_PYBULLET_WS", TEACHING_DIR / "lbr_pybullet_ros"))
MAX_PATH_POSES = 100


def load_twin_kinematics(project: Path = DEFAULT_TWIN_PROJECT, workspace: Path = DEFAULT_TWIN_WS):
    """The twin's own Kinematics and cartesian_plan (same model, TCP and IK as the running twin)."""
    os.environ["LBR_PYBULLET_PROJECT"] = str(project)
    src = Path(workspace) / "src" / "lbr_pybullet_tutorial"
    if str(src) not in sys.path:
        sys.path.insert(0, str(src))
    from lbr_pybullet_tutorial.model import Kinematics
    from lbr_pybullet_tutorial.planning import cartesian_plan
    return Kinematics(), cartesian_plan


def quat_to_rpy(q):
    x, y, z, w = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


# ---------------------------------------------------------------------------------------------- programs
def _axis(value) -> np.ndarray:
    if isinstance(value, str):
        v = {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}.get(value.lower())
        if v is None:
            raise ValueError(f"axis must be x, y, z or a vector, not {value!r}")
    else:
        v = value
    v = np.asarray(v, float)
    if v.shape != (3,) or not np.isfinite(v).all() or np.linalg.norm(v) < 1e-9:
        raise ValueError("axis must be a non-zero 3-vector")
    return v / np.linalg.norm(v)


def load_program(path) -> dict:
    prog = json.loads(Path(path).read_text())
    kind = prog.get("type")
    if kind == "cartesian_line":
        _axis(prog.get("axis", "x"))
        amp, cycles = float(prog.get("amplitude_mm", 0)), int(prog.get("cycles", 1))
        if not (0 < amp <= 150 and 1 <= cycles <= 40):
            raise ValueError("cartesian_line needs 0 < amplitude_mm <= 150 and 1 <= cycles <= 40")
    elif kind == "cartesian_waypoints":
        offs = np.asarray(prog.get("offsets_mm", []), float)
        if offs.ndim != 2 or offs.shape[1] != 3 or not 1 <= len(offs) <= 98 or np.abs(offs).max() > 150:
            raise ValueError("offsets_mm must be 1..98 rows of [dx, dy, dz] within ±150 mm")
    elif kind == "joint_sequence":
        offs = np.asarray(prog.get("offsets_deg", []), float)
        if offs.ndim != 2 or offs.shape[1] != 7 or not 1 <= len(offs) <= 50 or np.abs(offs).max() > 30:
            raise ValueError("offsets_deg must be 1..50 rows of 7 joint offsets within ±30 deg")
    else:
        raise ValueError("type must be cartesian_line, cartesian_waypoints or joint_sequence")
    prog.setdefault("name", Path(path).stem)
    prog.setdefault("description", "")
    prog["path"] = str(path)
    return prog


def program_waypoints(prog: dict, xyz0, quat0, amplitude_mm: float | None = None):
    """Cartesian programs -> list of (xyz, quat) in the robot base frame, ending at the start pose."""
    xyz0 = np.asarray(xyz0, float)
    if prog["type"] == "cartesian_line":
        a = _axis(prog.get("axis", "x")) * (amplitude_mm if amplitude_mm is not None else prog["amplitude_mm"]) / 1000.0
        pts = []
        for _ in range(int(prog.get("cycles", 1))):
            pts += [xyz0 + a, xyz0 - a]
    else:
        offs = np.asarray(prog["offsets_mm"], float) / 1000.0
        pts = [xyz0 + o for o in offs] * int(prog.get("repeat", 1))
    pts.append(xyz0)
    if len(pts) > MAX_PATH_POSES:
        raise ValueError(f"program has {len(pts)} poses; the twin takes at most {MAX_PATH_POSES}")
    return [(p.tolist(), list(quat0)) for p in pts]


def joint_targets(prog: dict, q_start) -> list:
    q_start = np.asarray(q_start, float)
    rows = [q_start + np.radians(o) for o in np.asarray(prog["offsets_deg"], float)] * int(prog.get("repeat", 1))
    return rows + [q_start.copy()]


# ---------------------------------------------------------------------------------------------- planning checks
class TwinPlanner:
    """Plans like the twin and checks the box of the mirror around the armed pose q0."""

    def __init__(self, kin, cartesian_plan, box_rad=0.35, margin_deg=3.0):
        self.kin, self._plan = kin, cartesian_plan
        self.limit = box_rad - math.radians(margin_deg)
        self.box = box_rad

    def fk(self, q):
        return self.kin.fk(list(map(float, q)))

    def _check(self, positions, q0, what):
        P = np.asarray(positions, float)
        dev = np.max(np.abs(P - np.asarray(q0, float)), axis=0)
        j = int(np.argmax(dev))
        if dev[j] > self.limit:
            return False, (f"{what}: A{j + 1} would move {math.degrees(dev[j]):.1f}° from the armed pose; the mirror "
                           f"allows {math.degrees(self.box):.0f}° (checked with a {math.degrees(self.box - self.limit):.0f}° margin)"), dev
        return True, "", dev

    def check_cartesian(self, q_now, q0, waypoints, what="path"):
        """-> (ok, message, info) with info = dict(duration_s, points, max_dev_deg[7])."""
        try:
            plan = self._plan(self.kin, list(map(float, q_now)), waypoints)
        except ValueError as exc:
            return False, f"{what}: the twin cannot plan it ({exc})", None
        ok, msg, dev = self._check(plan.positions, q0, what)
        return ok, msg, dict(duration_s=float(plan.times[-1]), points=len(plan.times),
                             max_dev_deg=np.degrees(dev).round(1).tolist())

    def check_joints(self, q0, targets, what="joint goal"):
        ok, msg, dev = self._check(targets, q0, what)
        return ok, msg, dict(max_dev_deg=np.degrees(dev).round(1).tolist())

    def max_line_amplitude(self, q_now, q0, prog, quat0, xyz0, hi_mm=None):
        """Largest amplitude (mm, 1 mm steps) of a cartesian_line program that stays inside the box."""
        lo, hi = 0.0, float(hi_mm or prog["amplitude_mm"])
        for _ in range(8):
            mid = (lo + hi) / 2
            ok, _, _ = self.check_cartesian(q_now, q0, program_waypoints(prog, xyz0, quat0, amplitude_mm=mid))
            lo, hi = (mid, hi) if ok else (lo, mid)
        return math.floor(lo)


# ---------------------------------------------------------------------------------------------- execution
def program_steps(prog: dict, q_start, planner) -> list:
    """-> [(label, 'pose', (xyz, quat)) | (label, 'joint', q)]: one twin goal per step, so that the robot can catch
    up with the twin at every corner (the mirror lags about 0.3 s; without a stop it would cut the ends short)."""
    if prog["type"] == "joint_sequence":
        rows = joint_targets(prog, q_start)
        return [(("start" if i == len(rows) - 1 else f"joint goal {i + 1}"), "joint", q) for i, q in enumerate(rows)]
    xyz0, quat0 = planner.fk(q_start)
    wps = program_waypoints(prog, xyz0, quat0, prog.get("amplitude_override_mm"))
    steps = []
    for i, (xyz, quat) in enumerate(wps):
        d = (np.asarray(xyz) - np.asarray(xyz0)) * 1000
        label = "start" if i == len(wps) - 1 else f"({d[0]:+.0f}, {d[1]:+.0f}, {d[2]:+.0f}) mm"
        steps.append((label, "pose", (xyz, quat)))
    return steps


def check_program(prog: dict, q_now, q0, planner):
    """-> (ok, message, info) for the whole program, planned like the twin."""
    if prog["type"] == "joint_sequence":
        targets = joint_targets(prog, q_now)
        ok, msg, info = planner.check_joints(q0, targets, prog["name"])
        info["duration_s"] = 4.0 * len(targets)
        return ok, msg, info
    xyz0, quat0 = planner.fk(q_now)
    wps = program_waypoints(prog, xyz0, quat0, prog.get("amplitude_override_mm"))
    ok, msg, info = planner.check_cartesian(q_now, q0, wps, prog["name"])
    if not ok and prog["type"] == "cartesian_line" and info is not None:
        best = planner.max_line_amplitude(q_now, q0, dict(prog, amplitude_override_mm=None), quat0, xyz0,
                                          hi_mm=prog.get("amplitude_override_mm") or prog["amplitude_mm"])
        msg += f". Largest amplitude inside the box from here: {best} mm"
        info["max_amplitude_mm"] = best
    return ok, msg, info


class ProgramRunner:
    """Runs program steps one twin goal at a time. Drive it with on_event() (twin status events) and tick()."""

    def __init__(self, steps, send_pose, send_joint, dwell_s=1.0, max_wait_extra_s=3.0):
        self.steps, self.send_pose, self.send_joint = steps, send_pose, send_joint
        self.dwell_s, self.max_wait_extra_s = dwell_s, max_wait_extra_s
        self.i, self.phase, self.t = 0, "send", 0.0
        self.error = None

    @property
    def done(self) -> bool:
        return self.phase in ("done", "failed", "stopped")

    def text(self) -> str:
        if self.phase == "done":
            return f"done: {len(self.steps)} steps"
        if self.phase in ("failed", "stopped"):
            return f"{self.phase} at step {self.i + 1}/{len(self.steps)}" + (f": {self.error}" if self.error else "")
        verb = {"send": "sending", "wait": "twin moving", "dwell": "robot catching up"}[self.phase]
        return f"step {self.i + 1}/{len(self.steps)} {self.steps[self.i][0]}: {verb}"

    def stop(self, why="stopped by the operator"):
        if not self.done:
            self.phase, self.error = "stopped", why

    def on_event(self, ev: dict, now: float):
        if self.phase != "wait":
            return
        kind = ev.get("event")
        if kind == "succeeded":
            self.phase, self.t = "dwell", now
        elif kind in ("failed", "rejected"):
            self.phase, self.error = "failed", ev.get("reason") or ev.get("message") or kind

    def tick(self, now: float, robot_caught_up: bool | None = None):
        if self.phase == "send":
            label, kind, target = self.steps[self.i]
            (self.send_pose(*target) if kind == "pose" else self.send_joint(target))
            self.phase, self.t = "wait", now
        elif self.phase == "wait" and now - self.t > 150.0:
            self.phase, self.error = "failed", "no result from the twin"
        elif self.phase == "dwell":
            waited = now - self.t
            if (waited >= self.dwell_s and robot_caught_up is not False) or waited >= self.dwell_s + self.max_wait_extra_s:
                self.i += 1
                self.phase = "done" if self.i >= len(self.steps) else "send"


# ---------------------------------------------------------------------------------------------- headless runner
def main(argv=None) -> None:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    from .mirror_core import JOINT_NAMES
    from .sim_to_real_mirror import _pick

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("program", help="program JSON (see programs/)")
    ap.add_argument("--sim-domain", type=int, default=int(os.environ.get("MIRROR_SIM_DOMAIN", 87)))
    ap.add_argument("--box", type=float, default=0.35)
    ap.add_argument("--amplitude-mm", type=float, default=None, help="override cartesian_line amplitude")
    ap.add_argument("--check-only", action="store_true")
    ap.add_argument("--dwell", type=float, default=1.0, help="stop at every corner so the robot catches up (s)")
    a = ap.parse_args(None if argv is None else argv)
    prog = load_program(a.program)
    kin, plan = load_twin_kinematics()
    print("", flush=True)        # PyBullet's URDF warnings end without a newline
    planner = TwinPlanner(kin, plan, a.box)
    rclpy.init(domain_id=a.sim_domain)
    node = Node("twin_program")
    q = {"v": None}
    events = []
    node.create_subscription(JointState, "/lbr/joint_states", lambda m: q.__setitem__("v", _pick(m)), 10)
    node.create_subscription(String, "/lbr_tutorial/status", lambda m: events.append(json.loads(m.data)), 10)
    pub_pose = node.create_publisher(PoseStamped, "/lbr_tutorial/pose_goal", 10)
    pub_goal = node.create_publisher(JointState, "/lbr_tutorial/joint_goal", 10)
    end = time.monotonic() + 15
    while q["v"] is None and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if q["v"] is None:
        sys.exit("no twin joint states in the sim domain")
    q0 = q["v"].copy()

    try:
        if a.amplitude_mm is not None:
            prog["amplitude_override_mm"] = a.amplitude_mm
        ok, msg, info = check_program(prog, q0, q0, planner)
        print(f"{prog['name']}: {'OK' if ok else 'REFUSED'}; about {info and info['duration_s']:.0f} s of motion; "
              f"largest joint change from the start {info and max(info['max_dev_deg'])} deg")
        if not ok:
            sys.exit("REFUSED: " + msg)
        if a.check_only:
            return
        steps = program_steps(prog, q0, planner)

        def send_pose(xyz, quat):
            ps = PoseStamped()
            ps.header.frame_id = "lbr_link_0"
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = xyz
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = quat
            pub_pose.publish(ps)

        def send_joint(qt):
            pub_goal.publish(JointState(name=list(JOINT_NAMES), position=[float(v) for v in qt]))

        runner = ProgramRunner(steps, send_pose, send_joint, dwell_s=a.dwell)
        last = ""
        while not runner.done:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            while events:
                runner.on_event(events.pop(0), now)
            runner.tick(now)
            if runner.text() != last:
                last = runner.text()
                print("  " + last, flush=True)
        if runner.phase != "done":
            sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
