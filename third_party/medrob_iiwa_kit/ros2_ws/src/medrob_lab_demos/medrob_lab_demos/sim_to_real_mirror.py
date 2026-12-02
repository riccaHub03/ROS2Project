"""Mirror the PyBullet twin onto the real KUKA iiwa through lbr-stack, with filters and limits.

The simulation and the robot live in two separate ROS 2 domains; this process is the only bridge:

    sim domain (default 87, PyBullet workbench)          robot domain (default 30, lbr-stack)
      /lbr/joint_states  --read-->  [ MirrorFilter ]  --write-->  /lbr/command/joint_position  (100 Hz)
      /lbr_tutorial/joint_goal  <--align (sim moves)--  /lbr/joint_states, /lbr/state (hardware only)

Nothing moves until the operator ARMS. Absolute mode (default) arms only when the twin matches the robot
(press [a] first: the SIMULATION moves to the robot's pose, the robot never jumps).

    ros2 run medrob_lab_demos sim_to_real_mirror --sim-domain 87 --robot-domain 30 \
        --ros-args --params-file mirror_safe.yaml

Keys: a align twin to robot | SPACE arm/disarm | h hold/resume | q quit.  Services in the robot domain:
/mirror/arm (std_srvs/SetBool), /mirror/align (std_srvs/Trigger), /mirror/hold (std_srvs/SetBool).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .mirror_core import JOINT_NAMES, MirrorFilter, MirrorLimits

try:
    from lbr_fri_idl.msg import LBRJointPositionCommand, LBRState
except ImportError:  # pragma: no cover - explained at start-up
    LBRJointPositionCommand = LBRState = None

COMMANDING_ACTIVE = 4   # KUKA FRI ESessionState: IDLE 0, MONITORING_WAIT 1, MONITORING_READY 2, COMMANDING_WAIT 3


def _pick(msg: JointState) -> np.ndarray | None:
    index = {name: i for i, name in enumerate(msg.name)}
    if not all(n in index for n in JOINT_NAMES) or len(msg.position) < len(msg.name):
        return None
    q = np.array([msg.position[index[n]] for n in JOINT_NAMES], dtype=float)
    return q if np.all(np.isfinite(q)) else None


class Mirror:
    def __init__(self, sim_node: Node, robot_node: Node):
        self.sim, self.robot = sim_node, robot_node
        dyn = ParameterDescriptor(dynamic_typing=True)

        class _P:   # declare with dynamic typing; numbers given as ints ('-p box:=1') are cast to float
            def __init__(self, value):
                self.value = value

        def p(name, default):
            value = robot_node.declare_parameter(name, default, dyn).value
            return _P(float(value) if isinstance(default, float) else value)

        lim = MirrorLimits(
            rate_hz=p("rate_hz", 100.0).value, lowpass_tau=p("lowpass_tau", 0.2).value,
            track_gain=p("track_gain", 10.0).value, max_vel=p("max_vel", 0.25).value,
            max_acc=p("max_acc", 0.5).value, box=p("box", 0.35).value,
            limit_margin_deg=p("limit_margin_deg", 5.0).value, stale_input_s=p("stale_input_s", 0.2).value,
            max_track_err=p("max_track_err", 0.1).value, align_tol=p("align_tol", 0.05).value,
            max_tcp_speed=p("max_tcp_speed", 0.2).value, tool_length=p("tool_length", 0.0).value)
        self.filter = MirrorFilter(lim, mode=p("mode", "absolute").value)
        self.robot_stale_s = p("robot_stale_s", 0.2).value
        self.log_path = p("log_path", "").value
        sim_states = p("sim_joint_states_topic", "/lbr/joint_states").value
        sim_goal = p("sim_joint_goal_topic", "/lbr_tutorial/joint_goal").value
        robot_states = p("robot_joint_states_topic", "/lbr/joint_states").value
        robot_fri_state = p("robot_state_topic", "/lbr/state").value
        command_topic = p("command_topic", "/lbr/command/joint_position").value

        self.lock = threading.RLock()
        self.q_sim = self.q_meas = None
        self.t_sim = self.t_meas = -1e9
        self.session_state = None
        self.hold = False
        self.aligning = False
        self.aligned_since = None
        self.align_request = None     # request_id the twin gave our align goal (from /lbr_tutorial/status)
        self.align_finished = False
        self.align_sent_at = 0.0
        self.last_reason = "not armed yet"
        self.stats = dict(ticks=0, max_cmd_sim=0.0, max_track=0.0, clamped=0, vel_limited=0, tcp_limited=0,
                              held=0)
        self._log_file = self._log = None
        self.t0 = time.monotonic()
        self.last_tick = None

        sim_node.create_subscription(JointState, sim_states, self._on_sim, 10)
        self.pub_goal = sim_node.create_publisher(JointState, sim_goal, 10)
        sim_node.create_subscription(String, "/lbr_tutorial/status", self._on_sim_status, 10)
        robot_node.create_subscription(JointState, robot_states, self._on_robot, 10)
        robot_node.create_subscription(LBRState, robot_fri_state, self._on_fri_state, 10)
        self.pub_cmd = robot_node.create_publisher(LBRJointPositionCommand, command_topic, 1)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_status = robot_node.create_publisher(String, "/mirror/status", latched)
        robot_node.create_service(SetBool, "/mirror/arm", self._srv_arm)
        robot_node.create_service(Trigger, "/mirror/align", self._srv_align)
        robot_node.create_service(SetBool, "/mirror/hold", self._srv_hold)
        robot_node.create_timer(lim.dt, self._control)
        robot_node.create_timer(0.2, self._publish_status)
        robot_node.create_timer(1.0, self._print_line)
        self.info(f"mode={self.filter.mode} rate={lim.rate_hz:.0f} Hz tau={lim.lowpass_tau} s "
                  f"v_max={lim.max_vel} rad/s a_max={lim.max_acc} rad/s^2 box=+/-{lim.box} rad "
                  f"margin={lim.limit_margin_deg} deg tcp<={lim.max_tcp_speed} m/s | sim {sim_states} -> robot {command_topic}")

    # ---------------------------------------------------------------- inputs
    def _on_sim(self, msg: JointState) -> None:
        q = _pick(msg)
        if q is not None:
            with self.lock:
                self.q_sim, self.t_sim = q, time.monotonic()

    def _on_robot(self, msg: JointState) -> None:
        q = _pick(msg)
        if q is not None:
            with self.lock:
                self.q_meas, self.t_meas = q, time.monotonic()

    def _on_fri_state(self, msg) -> None:
        with self.lock:
            self.session_state = int(msg.session_state)

    def _on_sim_status(self, msg: String) -> None:
        if not self.aligning:
            return
        try:
            data = json.loads(msg.data)
            event, request = data.get("event"), data.get("request_id")
        except (json.JSONDecodeError, AttributeError):
            return
        with self.lock:
            if event == "accepted" and self.align_request is None:
                self.align_request = request
            elif request is not None and request == self.align_request and event in ("succeeded", "failed"):
                self.align_finished = True
            elif event == "rejected" and self.align_request is None:
                self.warn(f"the twin rejected the align goal ({data.get('reason', '')}); press [a] again")
        self.info(f"twin: {event}")

    # ---------------------------------------------------------------- actions
    def info(self, text: str) -> None:
        self.robot.get_logger().info(text)

    def warn(self, text: str) -> None:
        self.robot.get_logger().warning(text)

    def _fresh(self, now: float) -> tuple[bool, bool]:
        return now - self.t_meas < self.robot_stale_s, now - self.t_sim < self.filter.lim.stale_input_s

    def align(self) -> tuple[bool, str]:
        with self.lock:
            if self.filter.armed:
                return False, "disarm before aligning"
            robot_ok, _ = self._fresh(time.monotonic())
            if not robot_ok:
                return False, "no fresh robot joint state; is lbr-stack running in the robot domain?"
            goal = JointState(name=list(JOINT_NAMES), position=[float(x) for x in self.q_meas])
            self.aligning = True
            self.aligned_since = None
            self.align_request = None
            self.align_finished = False
            self.align_sent_at = time.monotonic()
        self.pub_goal.publish(goal)
        text = "sent the robot pose to the twin: " + " ".join(f"{math.degrees(x):.1f}" for x in goal.position)
        self.info(text + " deg; wait for 'aligned' then arm")
        return True, text

    def arm(self, on: bool) -> tuple[bool, str]:
        with self.lock:
            if not on:
                self._disarm("operator", hold_measured=False)
                return True, "disarmed"
            if self.filter.armed:
                return True, "already armed"
            if self.aligning:
                return False, "the twin is still aligning; wait for 'aligned' (or press [a] again)"
            now = time.monotonic()
            robot_ok, sim_ok = self._fresh(now)
            if not robot_ok:
                return False, "no fresh robot joint state"
            if not sim_ok:
                return False, "no fresh simulation joint state (is the workbench running in the sim domain?)"
            if self.session_state is not None and self.session_state != COMMANDING_ACTIVE:
                return False, (f"FRI session state is {self.session_state}, need {COMMANDING_ACTIVE} "
                               "(COMMANDING_ACTIVE): start LBRServer on the smartPAD and hold the enabling switch")
            try:
                self.filter.arm(self.q_meas, self.q_sim)
            except ValueError as error:
                return False, str(error)
            self.hold = False
            self.aligning = False
            self.stats = dict(ticks=0, max_cmd_sim=0.0, max_track=0.0, clamped=0, vel_limited=0, tcp_limited=0,
                              held=0)
            self._open_log()
            self.last_tick = None
            self.last_reason = "armed"
        self.warn("ARMED: the robot now follows the twin (SPACE disarms)")
        return True, "armed"

    def set_hold(self, on: bool) -> tuple[bool, str]:
        with self.lock:
            self.hold = on
        self.info("HOLD: decelerating, sim motion ignored" if on else "resumed following the twin")
        return True, "hold" if on else "following"

    def _disarm(self, reason: str, hold_measured: bool) -> None:
        was_armed = self.filter.armed
        self.filter.disarm()
        self.last_reason = reason
        if was_armed and hold_measured and self.q_meas is not None:
            self.pub_cmd.publish(LBRJointPositionCommand(joint_position=[float(x) for x in self.q_meas]))
        self._close_log()
        if was_armed:
            self.warn(f"DISARMED ({reason}); the robot holds its last command")

    # ---------------------------------------------------------------- control loop
    def _control(self) -> None:
        with self.lock:
            if self.aligning and not self.filter.armed and self.q_sim is not None and self.q_meas is not None:
                # Report 'aligned' only once the twin's align trajectory has ended (its 'succeeded' event, or, for a
                # twin without /lbr_tutorial/status, 1 s within 0.01 rad); otherwise the workbench rejects the next
                # goal as busy.
                now_a = time.monotonic()
                if float(np.max(np.abs(self.q_sim - self.q_meas))) < 0.01:
                    self.aligned_since = self.aligned_since or now_a
                    no_status = self.align_request is None and now_a - self.align_sent_at > 2.0
                    if (self.align_finished or no_status) and now_a - self.aligned_since > 1.0:
                        self.aligning = False
                        self.info("aligned: twin and robot agree; press SPACE to arm")
                else:
                    self.aligned_since = None
            if not self.filter.armed:
                return
            now = time.monotonic()
            robot_ok, sim_ok = self._fresh(now)
            if not robot_ok:
                self._disarm("robot joint state stale", hold_measured=False)
                return
            if self.session_state is not None and self.session_state != COMMANDING_ACTIVE:
                self._disarm(f"FRI session left COMMANDING_ACTIVE (state {self.session_state})", False)
                return
            track = self.filter.tracking_error(self.q_meas)
            if track > self.filter.lim.max_track_err:
                self._disarm(f"tracking error {track:.3f} rad > {self.filter.lim.max_track_err}", True)
                return
            dt = None if self.last_tick is None else now - self.last_tick
            self.last_tick = now
            res = self.filter.tick(self.q_sim if sim_ok and not self.hold else None, dt)
            self.pub_cmd.publish(LBRJointPositionCommand(joint_position=[float(x) for x in res.command]))
            s = self.stats
            s["ticks"] += 1
            s["max_cmd_sim"] = max(s["max_cmd_sim"], float(np.max(np.abs(res.command - self.q_sim))))
            s["max_track"] = max(s["max_track"], track)
            s["clamped"] += int(res.clamped)
            s["vel_limited"] += int(res.vel_limited)
            s["tcp_limited"] += int(res.tcp_limited)
            s["held"] += int(res.holding)
            if self._log is not None:
                self._log.writerow([f"{now - self.t0:.6f}", *(f"{x:.6f}" for x in self.q_sim),
                                    *(f"{x:.6f}" for x in res.command), *(f"{x:.6f}" for x in self.q_meas),
                                    int(res.clamped), int(res.vel_limited), int(res.tcp_limited),
                                    int(res.holding)])

    def _open_log(self) -> None:
        if not self.log_path:
            return
        os.makedirs(os.path.dirname(os.path.abspath(self.log_path)), exist_ok=True)
        new = not os.path.exists(self.log_path)
        self._log_file = open(self.log_path, "a", newline="")
        self._log = csv.writer(self._log_file)
        if new:
            self._log.writerow(["t", *(f"sim_{n}" for n in JOINT_NAMES), *(f"cmd_{n}" for n in JOINT_NAMES),
                                *(f"meas_{n}" for n in JOINT_NAMES), "clamped", "vel_limited", "tcp_limited",
                                "holding"])

    def _close_log(self) -> None:
        if self._log_file is not None:
            self._log_file.close()
        self._log_file = self._log = None

    # ---------------------------------------------------------------- status
    def status(self) -> dict:
        with self.lock:
            now = time.monotonic()
            robot_ok, sim_ok = self._fresh(now)
            gap = (float(np.max(np.abs(self.q_sim - self.q_meas)))
                   if self.q_sim is not None and self.q_meas is not None else None)
            return dict(armed=self.filter.armed, mode=self.filter.mode, hold=self.hold, aligning=self.aligning,
                        robot_state_fresh=robot_ok,
                        sim_state_fresh=sim_ok, fri_session_state=self.session_state, twin_gap_rad=gap,
                        last_reason=self.last_reason, **self.stats)

    def _publish_status(self) -> None:
        self.pub_status.publish(String(data=json.dumps(self.status())))

    def _print_line(self) -> None:
        s = self.status()
        gap = "n/a" if s["twin_gap_rad"] is None else f"{math.degrees(s['twin_gap_rad']):.1f} deg"
        state = "ARMED" + (" (HOLD)" if s["hold"] else "") if s["armed"] else "idle"
        print(f"\r[{state}] twin-robot gap {gap} | robot {'ok' if s['robot_state_fresh'] else 'NO DATA'} | "
              f"sim {'ok' if s['sim_state_fresh'] else 'NO DATA'} | FRI {s['fri_session_state']} | "
              f"clamped {s['clamped']} vel-lim {s['vel_limited']} tcp-lim {s['tcp_limited']} | {s['last_reason']}    ",
              end="", flush=True)

    # ---------------------------------------------------------------- services
    def _srv_arm(self, req, res):
        res.success, res.message = self.arm(req.data)
        return res

    def _srv_align(self, req, res):
        res.success, res.message = self.align()
        return res

    def _srv_hold(self, req, res):
        res.success, res.message = self.set_hold(req.data)
        return res

    def close(self) -> None:
        with self.lock:
            self._disarm("shutdown", hold_measured=False)


def _keyboard(mirror: Mirror, stop: threading.Event) -> None:
    if not sys.stdin.isatty():
        return
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        print("\nkeys: [a] align twin to robot  [SPACE] arm/disarm  [h] hold/resume  [q] quit")
        while not stop.is_set():
            ready, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not ready:
                continue
            key = sys.stdin.read(1)
            if key == "a":
                ok, text = mirror.align()
            elif key == " ":
                ok, text = mirror.arm(not mirror.filter.armed)
            elif key == "h":
                ok, text = mirror.set_hold(not mirror.hold)
            elif key in ("q", "\x03"):
                stop.set()
                break
            else:
                continue
            if not ok:
                print(f"\n  refused: {text}")
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)


def main(argv=None) -> None:
    argv = sys.argv if argv is None else argv
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sim-domain", type=int, default=int(os.environ.get("MIRROR_SIM_DOMAIN", 87)))
    parser.add_argument("--robot-domain", type=int, default=int(os.environ.get("MIRROR_ROBOT_DOMAIN", 30)))
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv)[1:])
    if LBRJointPositionCommand is None:
        sys.exit("lbr_fri_idl not found: source the lbr-stack install (setup.bash) before running the mirror")
    if args.sim_domain == args.robot_domain:
        sys.exit("sim and robot must use different ROS domains (both lbr-stack and the workbench use /lbr/...)")

    ctx_sim, ctx_robot = Context(), Context()
    rclpy.init(args=argv, context=ctx_sim, domain_id=args.sim_domain)
    rclpy.init(args=argv, context=ctx_robot, domain_id=args.robot_domain)
    sim_node = Node("sim_to_real_mirror_sim", context=ctx_sim)
    robot_node = Node("sim_to_real_mirror", context=ctx_robot)
    mirror = Mirror(sim_node, robot_node)
    robot_node.get_logger().info(f"sim domain {args.sim_domain}, robot domain {args.robot_domain}, "
                                 f"ROS_LOCALHOST_ONLY={os.environ.get('ROS_LOCALHOST_ONLY', '0')}")
    stop = threading.Event()
    executors, threads = [], []
    for node, ctx in ((sim_node, ctx_sim), (robot_node, ctx_robot)):
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        executors.append(ex)
        threads.append(th)
    keys = threading.Thread(target=_keyboard, args=(mirror, stop), daemon=True)
    keys.start()
    try:
        while not stop.is_set() and ctx_sim.ok() and ctx_robot.ok():
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        mirror.close()
        time.sleep(0.05)
        for ex in executors:
            ex.shutdown(timeout_sec=1.0)
        for th in threads:
            th.join(timeout=2.0)
        sim_node.destroy_node()
        robot_node.destroy_node()
        for ctx in (ctx_sim, ctx_robot):
            if ctx.ok():
                rclpy.shutdown(context=ctx)
        print()


if __name__ == "__main__":
    main()
