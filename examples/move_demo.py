#!/usr/bin/env python3
"""Move the KUKA LBR iiwa 7 from this laptop: a small joint-space demo over lbr-stack (FRI 1.16).

    this program --/lbr/command/joint_position, 100 Hz--> lbr_fri_ros2 driver --FRI, UDP, 10 ms--> LBRServer
    (KUKA controller) --> robot;  the driver publishes /lbr/joint_states and /lbr/state back.

What it does, starting from wherever the robot stands:
    A1 (base) turns +15 deg and -15 deg, A6 (wrist) tilts +-10 deg, A7 (flange) spins +-30 deg, then back to the start.

Safety: every joint <= 0.2 rad/s with smooth (cosine) starts and stops; every waypoint >= 10 deg inside the joint limits;
the program stops sending when the joint states stop, when the FRI session leaves COMMANDING_ACTIVE (enabling switch
or Start released in T1; STOP key or emergency stop in AUT), when the operating mode changes, when the commanded and
measured angles differ by more than 0.08 rad, or on Ctrl-C. When nothing is sent, the driver keeps the last command:
the robot holds still. In AUT (no enabling switch) motion needs --aut, a typed y and a 3 s countdown.

Run (after `source ~/medrob_iiwa_kit/scripts/env.sh`, the driver and LBRServer; see the kit's README.md):
    python3 move_demo.py            # shows the plan, asks y, moves
    python3 move_demo.py --dry-run  # shows the plan only
    python3 move_demo.py --scale 0.5
    python3 move_demo.py --aut      # robot in AUT
"""
from __future__ import annotations

import argparse
import csv
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

try:
    from lbr_fri_idl.msg import LBRJointPositionCommand, LBRState
except ImportError as e:
    raise SystemExit("lbr_fri_idl not found: run `source ../env.sh` first") from e

JOINTS = [f"lbr_A{i}" for i in range(1, 8)]
LIMITS_DEG = np.array([170, 120, 170, 120, 170, 120, 175], float)   # iiwa 7 R800, from the lbr-stack model
MARGIN_DEG = 10.0
COMMANDING_ACTIVE = 4                                                # LBRState.session_state
SESSION = {0: "IDLE", 1: "MONITORING_WAIT", 2: "MONITORING_READY", 3: "COMMANDING_WAIT", 4: "COMMANDING_ACTIVE"}
MODE = {0: "T1", 1: "T2", 2: "AUT"}

# ---------------------------------------------------------------------------------------------- 1. the motion
# Each entry: joint offsets from the start pose (degrees, A1..A7). The robot goes through them in order.
WAYPOINTS_DEG = [
    ("A1 +15", [15, 0, 0, 0, 0, 0, 0]),
    ("A1 -15", [-15, 0, 0, 0, 0, 0, 0]),
    ("A6 +10", [0, 0, 0, 0, 0, 10, 0]),
    ("A6 -10", [0, 0, 0, 0, 0, -10, 0]),
    ("A7 +30", [0, 0, 0, 0, 0, 0, 30]),
    ("A7 -30", [0, 0, 0, 0, 0, 0, -30]),
    ("start", [0, 0, 0, 0, 0, 0, 0]),
]


def plan(q0, scale, vmax, pause):
    """Waypoints -> segments (q_from, q_to, duration). Cosine profile: peak speed = pi/2 * distance / duration."""
    segs, qa = [], q0.copy()
    for label, off in WAYPOINTS_DEG:
        qb = q0 + np.radians(off) * scale
        T = max(1.0, math.pi / 2 * float(np.max(np.abs(qb - qa))) / vmax)
        segs.append((label, qa, qb, T, pause))
        qa = qb
    return segs


def check_limits(segs):
    lim = np.radians(LIMITS_DEG - MARGIN_DEG)
    for label, _, qb, _, _ in segs:
        bad = np.where(np.abs(qb) > lim)[0]
        if len(bad):
            return f"waypoint '{label}' puts A{bad[0] + 1} within {MARGIN_DEG:.0f} deg of its limit"
    return None


# ---------------------------------------------------------------------------------------------- 2. the ROS 2 node
class MoveDemo(Node):
    def __init__(self, rate_hz=100.0, max_track_err=0.08, stale_s=0.25):
        super().__init__("move_demo")
        self.q = None             # measured joint angles (rad)
        self.q_time = 0.0
        self.session = None       # FRI session state (None on mock hardware: no /lbr/state)
        self.mode = None
        self.state_time = 0.0
        self.max_track_err, self.stale_s = max_track_err, stale_s
        self.create_subscription(JointState, "/lbr/joint_states", self.on_joints, 10)
        self.create_subscription(LBRState, "/lbr/state", self.on_state, 10)
        self.pub = self.create_publisher(LBRJointPositionCommand, "/lbr/command/joint_position", 1)
        self.segs, self.k, self.t0 = [], 0, 0.0
        self.done, self.fault, self.log = False, None, []
        self.timer = None
        self.start_mode = None
        self.rate_hz = rate_hz

    def on_joints(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in JOINTS):
            self.q = np.array([msg.position[idx[n]] for n in JOINTS])
            self.q_time = time.monotonic()

    def on_state(self, msg):
        self.session, self.mode, self.state_time = int(msg.session_state), int(msg.operation_mode), time.monotonic()

    def has_fri_state(self):
        return self.session is not None and time.monotonic() - self.state_time < 1.0

    # -- 3. streaming: called every 10 ms; computes where the robot should be now and sends it
    def start(self, segs):
        self.segs, self.k, self.t0 = segs, 0, time.monotonic()
        self.start_mode = self.mode if self.has_fri_state() else None
        self.timer = self.create_timer(1.0 / self.rate_hz, self.step)

    def command_now(self, now):
        while self.k < len(self.segs):
            label, qa, qb, T, pause = self.segs[self.k]
            t = now - self.t0
            if t < T + pause:
                s = 0.5 * (1 - math.cos(math.pi * min(t / T, 1.0)))      # 0 -> 1, zero speed at both ends
                return qa + s * (qb - qa), label
            self.k += 1
            self.t0 += T + pause
            print(f"  reached {label}")
        return None, None

    def step(self):
        if self.done:
            return
        now = time.monotonic()
        why = None
        if self.q is None or now - self.q_time > self.stale_s:
            why = "joint states stopped (driver stopped, or FRI left COMMANDING_ACTIVE)"
        elif self.has_fri_state() and self.session != COMMANDING_ACTIVE:
            why = (f"FRI session {SESSION.get(self.session, self.session)}: "
                   "enabling switch or Start released (T1), STOP key or emergency stop (AUT)?")
        elif self.start_mode is not None and self.has_fri_state() and self.mode != self.start_mode:
            why = f"operating mode changed {MODE.get(self.start_mode)} -> {MODE.get(self.mode, self.mode)}"
        q_cmd, label = self.command_now(now)
        if why is None and q_cmd is None:
            self.finish(None)
            return
        if why is None and np.max(np.abs(q_cmd - self.q)) > self.max_track_err:
            why = f"commanded and measured differ by {np.max(np.abs(q_cmd - self.q)):.3f} rad"
        if why:
            self.finish(why)
            return
        self.pub.publish(LBRJointPositionCommand(joint_position=[float(v) for v in q_cmd]))
        self.log.append([now, label] + list(q_cmd) + list(self.q))

    def finish(self, why):
        self.fault, self.done = why, True
        if self.timer is not None:
            self.timer.cancel()


# ---------------------------------------------------------------------------------------------- 4. main
def spin_until(node, cond, timeout):
    end = time.monotonic() + timeout
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if cond():
            return True
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scale", type=float, default=1.0, help="scale all offsets (0.1-1)")
    ap.add_argument("--vmax", type=float, default=0.2, help="max joint speed, rad/s (<= 0.3)")
    ap.add_argument("--pause", type=float, default=0.5, help="stop at each waypoint, s")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--yes", action="store_true",
                    help="T1: do not ask, start as soon as the robot is COMMANDING_ACTIVE (one person, both hands on "
                         "the smartPAD); ignored in AUT")
    ap.add_argument("--aut", action="store_true",
                    help="allow motion in AUT (no enabling switch): asks for y and counts down 3 s")
    ap.add_argument("--wait", type=float, default=120.0, help="seconds to wait for COMMANDING_ACTIVE")
    ap.add_argument("--log-dir", default=str(Path(__file__).resolve().parent / "results"))
    a = ap.parse_args()
    if not (0.0 < a.scale <= 1.0 and 0.0 < a.vmax <= 0.3):
        raise SystemExit("--scale must be in (0, 1] and --vmax in (0, 0.3]")

    rclpy.init()
    node = MoveDemo()
    try:
        print("waiting for /lbr/joint_states ...")
        if not spin_until(node, lambda: node.q is not None, 20.0):
            raise SystemExit("no joint states: is the driver running (and LBRServer started on the smartPAD)?")
        spin_until(node, node.has_fri_state, 1.5)
        if node.has_fri_state():
            if node.session != COMMANDING_ACTIVE and not a.dry_run:
                print(f"FRI session {SESSION.get(node.session)}: waiting up to {a.wait:.0f} s for COMMANDING_ACTIVE "
                      "(start LBRServer; T1: hold the enabling switch + Start, AUT: press Start) ...")
                if not spin_until(node, lambda: node.session == COMMANDING_ACTIVE, a.wait):
                    raise SystemExit("not COMMANDING_ACTIVE: start LBRServer (T1: hold the enabling switch + Start)")
            print(f"FRI session {SESSION.get(node.session)}, mode {MODE.get(node.mode, node.mode)}")
            aut = node.mode not in (0, 1)
            if aut and not a.aut and not a.dry_run:
                raise SystemExit(f"the robot is in {MODE.get(node.mode, node.mode)}: it would move without the enabling "
                                 "switch. Add --aut to allow it (asks for y and counts down 3 s), or switch to T1.")
        else:
            aut = False
            print("note: no /lbr/state (mock hardware?): FRI session not checked")

        q0 = node.q.copy()
        segs = plan(q0, a.scale, a.vmax, a.pause)
        print("start pose (deg):", " ".join(f"{v:7.1f}" for v in np.degrees(q0)))
        for label, qa, qb, T, _ in segs:
            print(f"  -> {label:7s} {T:4.1f} s   largest joint change {np.degrees(np.max(np.abs(qb - qa))):5.1f} deg")
        total = sum(T + p for _, _, _, T, p in segs)
        print(f"total {total:.0f} s at <= {a.vmax} rad/s per joint")
        bad = check_limits(segs)
        if bad:
            raise SystemExit(f"refused: {bad}. Jog the robot away from that limit first.")
        if a.dry_run:
            return
        if not aut:
            print("Clear 40 cm around the arm. T1: keep holding the enabling switch and Start until 'done'.")
            if not a.yes and input("move the robot? [y/N] ").strip().lower() != "y":
                return
        else:
            print(f"\n*** {MODE.get(node.mode)}: the robot will move WITHOUT the enabling switch ***\n"
                  "    - nobody within reach of the arm, the emergency stop within your reach\n"
                  "    - stop at any time: Ctrl-C here, or the STOP key / emergency stop on the smartPAD")
            if a.yes:
                print("    (--yes does not skip this question in AUT)")
            if input("move the robot? type y to start: ").strip().lower() != "y":
                return
            for k in (3, 2, 1):
                print(f"    starting in {k} s (Ctrl-C cancels)", flush=True)
                time.sleep(1.0)
            spin_until(node, lambda: False, 0.2)       # fresh joint states after the countdown
            if node.session != COMMANDING_ACTIVE or np.max(np.abs(node.q - q0)) > 0.01:
                raise SystemExit("the robot state changed during the countdown: not started")

        node.start(segs)
        try:
            spin_until(node, lambda: node.done, total + 10.0)
        except KeyboardInterrupt:
            node.finish("Ctrl-C")
        if not node.done:
            node.finish("timeout")
        print("done: back at the start pose" if node.fault is None else f"STOPPED: {node.fault}")
        if node.log:
            out = Path(a.log_dir)
            out.mkdir(parents=True, exist_ok=True)
            f = out / time.strftime("move_demo_%Y%m%d_%H%M%S.csv")
            t0 = node.log[0][0]
            with f.open("w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["t_s", "segment"] + [f"cmd_A{i}" for i in range(1, 8)] + [f"meas_A{i}" for i in range(1, 8)])
                for row in node.log:
                    w.writerow([f"{row[0] - t0:.3f}", row[1]] + [f"{v:.6f}" for v in row[2:]])
            err = max(float(np.max(np.abs(np.array(r[2:9]) - np.array(r[9:16])))) for r in node.log)
            print(f"log {f}  ({len(node.log)} commands, largest commanded-measured gap {np.degrees(err):.2f} deg)")
        if node.fault is not None:
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
