"""Large-range Cartesian control of the real iiwa 7 through lbr-stack's own twist_controller, with a safety supervisor.

lbr-stack's twist_controller (lbr_ros2_control/TwistController) turns a TCP twist on /lbr/command/twist (tip frame)
into joint positions every 10 ms with a damped pseudo-inverse of the KDL Jacobian (damping 0.02). It does not look
at joint limits or singular configurations. This window adds that:

* every 20 ms the commanded twist is mapped to joint velocities the same way (damped pseudo-inverse) and the joints
  are predicted 0.4 s ahead; if that prediction comes closer than min_margin_deg to a joint limit, or below the
  singularity thresholds, and is worse than now, the twist is set to zero (moves that get away are allowed);
* "Go" moves are simulated over the whole line first and refused if any sample breaks the limits;
* the stream stops (zero twist) when joint states stop, when the FRI session leaves COMMANDING_ACTIVE, on Stop/Esc.

The window also switches the driver between the mirror's joint-position controller and twist_controller.
Start the driver as for the mirror (domain 30), make sure the mirror is NOT armed, then:

    ros2 run medrob_lab_demos cartesian_jog                # robot domain 30
    ros2 run medrob_lab_demos cartesian_jog --domain 79    # lbr-stack mock with FRI state (scripts/twist_mock.sh)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np

LINEAR_MAX = 0.05          # m/s   (twist_controller allows 0.1)
ANGULAR_MAX = math.radians(10)
QD_MAX = math.radians(10)  # joint speed cap: near a singular configuration a small twist needs fast joints
DAMPING = 0.02             # = twist_controller inv_jac_ctrl.damping
HORIZON_S = 0.4
COMMANDING_ACTIVE = 4
FRI = {0: "IDLE", 1: "MONITORING_WAIT", 2: "MONITORING_READY", 3: "COMMANDING_WAIT", 4: "COMMANDING_ACTIVE"}
MODES = {0: "T1", 1: "T2", 2: "AUT"}


def dpinv(J, damping=DAMPING):
    return J.T @ np.linalg.inv(J @ J.T + damping ** 2 * np.eye(J.shape[0]))


def joint_speed_scale(dq):
    """-> (scale <= 1 that keeps every joint speed within QD_MAX, index of the fastest joint)."""
    j = int(np.argmax(np.abs(dq)))
    peak = float(abs(dq[j]))
    return (QD_MAX / peak if peak > QD_MAX else 1.0), j


def hand_over_to_joint_position(call, controllers, get_q, publish_q, n_listeners, settle_s=0.4, log=print):
    """Switch twist_controller -> lbr_joint_position_command_controller without a jump.

    lbr-stack's joint-position controller keeps the last /lbr/command/joint_position message it received, also
    while it is inactive, and does not clear it on activation. After the mirror is disarmed that message is the pose
    from before the Cartesian moves, so a plain switch would command a jump back there. This waits until the arm is
    still (the caller keeps sending a zero twist), sends the current measured pose to that topic, then switches.
    call(name, request), controllers() -> {name: state}, get_q() -> (q or None, age s), publish_q(q),
    n_listeners() -> number of subscribers on /lbr/command/joint_position. Returns a message for the window."""
    from controller_manager_msgs.srv import ConfigureController, LoadController, SwitchController
    ctrl = controllers()
    if not ctrl:
        return False, "controller_manager not reachable: not switched"
    name = "lbr_joint_position_command_controller"
    if name not in ctrl:
        call("load", LoadController.Request(name=name))
        call("configure", ConfigureController.Request(name=name))
    elif ctrl[name] == "unconfigured":
        call("configure", ConfigureController.Request(name=name))
    time.sleep(settle_s)
    q1, _ = get_q()
    time.sleep(0.1)
    q2, age = get_q()
    if q1 is None or q2 is None or age > 0.25:
        return False, "no fresh joint states: not switched"
    q1, q2 = np.asarray(q1, float), np.asarray(q2, float)
    if np.max(np.abs(q2 - q1)) > math.radians(0.05):
        return False, "the arm is still moving: not switched"
    if n_listeners() < 1:
        return False, f"{name} is not listening on /lbr/command/joint_position: not switched"
    for _ in range(5):
        publish_q(q2)
        time.sleep(0.02)
    time.sleep(0.1)
    ctrl = controllers()
    deact = [n for n in ("twist_controller", "forward_position_controller", "joint_trajectory_controller")
             if ctrl.get(n) == "active"]
    r = call("switch", SwitchController.Request(activate_controllers=[name], deactivate_controllers=deact,
                                                strictness=SwitchController.Request.STRICT))
    if not (r and r.ok):
        return False, "switch failed"
    time.sleep(0.3)
    q3, _ = get_q()
    jump = float(np.degrees(np.max(np.abs(np.asarray(q3, float) - q2)))) if q3 is not None else float("nan")
    log(f"hand-over: joints moved {jump:.3f} deg at the switch")
    return True, f"switched: {name} active; the joints moved {jump:.2f}° at the switch"


class Supervisor:
    """Pure logic (no ROS): metrics, the look-ahead gate, the line simulation and the closed-loop line follower."""

    def __init__(self, planner):
        self.P = planner                     # cartesian_planner.SafeCartesianPlanner: fk, jacobian, metrics, limits
        self.L = planner.L

    def _bad(self, m):
        L = self.L
        return (m["min_margin_deg"] < L.min_margin_deg, m["sigma_pos"] < L.min_sigma_pos,
                m["sigma_full"] < L.min_sigma_full)

    def gate(self, q, v_base, w_base):
        """-> (v, w, status). Zero twist when the 0.4 s prediction breaks a limit and is worse than now."""
        if np.linalg.norm(v_base) < 1e-9 and np.linalg.norm(w_base) < 1e-9:
            return v_base, w_base, "idle"
        J = self.P.jacobian(q)
        dq = dpinv(J) @ np.concatenate([v_base, w_base])
        scale, j = joint_speed_scale(dq)
        if scale < 1.0:                       # keep the direction, slow the whole twist down
            v_base, w_base, dq = v_base * scale, w_base * scale, dq * scale
        m_now = self.P.metrics(q, J)
        q_pred = q + dq * HORIZON_S
        m_pred = self.P.metrics(q_pred)
        bad_pred = self._bad(m_pred)
        worse = (m_pred["min_margin_deg"] < m_now["min_margin_deg"], m_pred["sigma_pos"] < m_now["sigma_pos"],
                 m_pred["sigma_full"] < m_now["sigma_full"])
        names = (f"A{m_pred['worst_joint']} within {m_pred['min_margin_deg']:.0f}° of its limit",
                 f"arm near a singular configuration (σpos {m_pred['sigma_pos']:.3f})",
                 f"wrist near a singular configuration (σ {m_pred['sigma_full']:.3f})")
        for b, w, name in zip(bad_pred, worse, names):
            if b and w:
                return np.zeros(3), np.zeros(3), "BLOCKED: " + name
        if scale < 1.0:
            return v_base, w_base, (f"moving, slowed to {scale * 100:.0f}% "
                                    f"(A{j + 1} at the {math.degrees(QD_MAX):.0f}°/s joint speed cap)")
        return v_base, w_base, "moving"

    def simulate_line(self, q0, d, dt=0.02, speed=0.03):
        """Simulate twist_controller following a straight line by d (m) with the closed-loop law used by Go."""
        q = np.asarray(q0, float).copy()
        p0, R0 = self.P.fk(q)
        target = p0 + np.asarray(d, float)
        m0 = self.P.metrics(q)
        # a metric that is already below its threshold at the start may not get worse than now (lets you move away)
        floor = (min(self.L.min_margin_deg, m0["min_margin_deg"] - 0.5), min(self.L.min_sigma_pos, m0["sigma_pos"] * 0.98),
                 min(self.L.min_sigma_full, m0["sigma_full"] * 0.98))
        worst = dict(min_margin_deg=180.0, sigma_pos=9.0, sigma_full=9.0, line_dev_mm=0.0)
        L = np.linalg.norm(d)
        u = np.asarray(d, float) / max(L, 1e-9)
        for _ in range(int(60 / dt)):
            p, R = self.P.fk(q)
            v, w, done = self.line_step(p, R, p0, R0, target, speed)
            if done:
                break
            dq = dpinv(self.P.jacobian(q)) @ np.concatenate([v, w])
            q = q + dq * joint_speed_scale(dq)[0] * dt
            m = self.P.metrics(q)
            dev = float(np.linalg.norm((p - p0) - np.dot(p - p0, u) * u)) * 1000
            worst["min_margin_deg"] = min(worst["min_margin_deg"], m["min_margin_deg"])
            worst["sigma_pos"] = min(worst["sigma_pos"], m["sigma_pos"])
            worst["sigma_full"] = min(worst["sigma_full"], m["sigma_full"])
            worst["line_dev_mm"] = max(worst["line_dev_mm"], dev)
            bad = (m["min_margin_deg"] < floor[0], m["sigma_pos"] < floor[1], m["sigma_full"] < floor[2])
            for b, name in zip(bad, ("joint limit", "arm singularity", "wrist singularity")):
                if b:
                    s = int(round(100 * np.dot(p - p0, u) / max(L, 1e-9)))
                    return False, (f"refused: at {s}% of the line it reaches the {name} margin "
                                   f"(A{m['worst_joint']} {m['min_margin_deg']:.0f}°, σpos {m['sigma_pos']:.3f}, "
                                   f"σ {m['sigma_full']:.3f})"), worst
        else:
            return False, "refused: the simulated move did not converge in 60 s", worst
        return True, (f"OK: {L * 1000:.0f} mm, min joint margin {worst['min_margin_deg']:.0f}°, "
                      f"min σpos {worst['sigma_pos']:.3f}, min σ {worst['sigma_full']:.3f}, "
                      f"max line deviation {worst['line_dev_mm']:.1f} mm"), worst

    @staticmethod
    def line_step(p, R, p0, R0, target, speed):
        """Closed-loop follower: along the line at 'speed' (slowing down over the last 3 cm), pulled back onto the
        line and to the start orientation. -> (v_base, w_base, done)."""
        to_go = target - p
        dist = float(np.linalg.norm(to_go))
        if dist < 0.0005:
            return np.zeros(3), np.zeros(3), True
        d = target - p0
        u = d / max(np.linalg.norm(d), 1e-9)
        along = min(speed, max(0.004, speed * dist / 0.03))
        off = (p - p0) - np.dot(p - p0, u) * u              # sideways error from the line
        v = along * (to_go / dist) - 2.0 * off
        n = np.linalg.norm(v)
        if n > LINEAR_MAX:
            v *= LINEAR_MAX / n
        Rerr = R0 @ R.T
        c = max(-1.0, min(1.0, (np.trace(Rerr) - 1) / 2))
        a = math.acos(c)
        w = np.zeros(3)
        if a > 1e-6:
            w = np.array([Rerr[2, 1] - Rerr[1, 2], Rerr[0, 2] - Rerr[2, 0], Rerr[1, 0] - Rerr[0, 1]]) / (2 * math.sin(a)) * a * 2.0
        return v, w, False


# ---------------------------------------------------------------------------------------------- ROS + window
def main(argv=None):
    import rclpy
    from controller_manager_msgs.srv import ListControllers, LoadController, SwitchController, ConfigureController
    from geometry_msgs.msg import Twist
    from PyQt5.QtCore import Qt, QTimer
    from PyQt5.QtGui import QFont
    from PyQt5.QtWidgets import (QApplication, QComboBox, QDoubleSpinBox, QGridLayout, QHBoxLayout, QLabel,
                                 QMainWindow, QMessageBox, QPushButton, QVBoxLayout, QWidget)
    from lbr_fri_idl.msg import LBRJointPositionCommand
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    from .cartesian_planner import Limits, SafeCartesianPlanner
    from .mirror_core import JOINT_NAMES
    from .sim_to_real_mirror import LBRState, _pick
    from .twin_control import load_twin_kinematics

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--domain", type=int, default=30)
    ap.add_argument("--min-margin-deg", type=float, default=15.0)
    ap.add_argument("--log-dir", default=os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "..", "logs", "cartesian_jog")),
                    help="a CSV per session: time, joints, TCP, commanded twist, status")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv if argv is None else argv)[1:])
    os.makedirs(a.log_dir, exist_ok=True)
    log_path = os.path.join(a.log_dir, time.strftime("cartesian_jog_%Y%m%d_%H%M%S.csv"))
    log_f = open(log_path, "w", buffering=1)
    log_f.write("t_s,twist_active," + ",".join(f"q{i + 1}_rad" for i in range(7)) + ",x_m,y_m,z_m,"
                "vx,vy,vz,wx,wy,wz,status\n")
    t_log0 = time.monotonic()
    print(f"log: {log_path}", flush=True)

    kin, _ = load_twin_kinematics()
    sup = Supervisor(SafeCartesianPlanner(kin, Limits(min_margin_deg=a.min_margin_deg)))
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(domain_id=a.domain, signal_handler_options=SignalHandlerOptions.NO)   # the window handles signals
    node = Node("cartesian_jog")
    st = dict(q=None, t_q=-1e9, fri=None, mode=None, t_fri=-1e9, mirror=None)
    lock = threading.Lock()

    def on_js(m):
        q = _pick(m)
        if q is not None:
            with lock:
                st["q"], st["t_q"] = q, time.monotonic()

    def on_fri(m):
        with lock:
            st["fri"], st["mode"], st["t_fri"] = int(m.session_state), int(m.operation_mode), time.monotonic()

    def on_mirror(m):
        try:
            st["mirror"] = json.loads(m.data)
        except json.JSONDecodeError:
            pass

    node.create_subscription(JointState, "/lbr/joint_states", on_js, 10)
    if LBRState is not None:
        node.create_subscription(LBRState, "/lbr/state", on_fri, 10)
    node.create_subscription(String, "/mirror/status", on_mirror,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pub = node.create_publisher(Twist, "/lbr/command/twist", 1)
    pub_jp = node.create_publisher(LBRJointPositionCommand, "/lbr/command/joint_position", 1)   # hand-over only
    cm = "/lbr/controller_manager"
    cli = dict(list=node.create_client(ListControllers, cm + "/list_controllers"),
               load=node.create_client(LoadController, cm + "/load_controller"),
               configure=node.create_client(ConfigureController, cm + "/configure_controller"),
               switch=node.create_client(SwitchController, cm + "/switch_controller"))
    def _spin():
        try:
            rclpy.spin(node)
        except Exception:      # shutdown while spinning
            pass
    threading.Thread(target=_spin, daemon=True).start()

    def call(name, req, timeout=4.0):
        c = cli[name]
        if not c.wait_for_service(timeout_sec=2.0):
            return None
        fut = c.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def controllers():
        r = call("list", ListControllers.Request())
        return {} if r is None else {c.name: c.state for c in r.controller}

    app = QApplication([sys.argv[0]])
    app.setFont(QFont("DejaVu Sans", 11))
    app.setStyle("Fusion")
    win = QMainWindow()
    win.setWindowTitle("Cartesian control · lbr-stack twist_controller")
    root = QWidget()
    lay = QVBoxLayout(root)
    title = QLabel(f"<b>Cartesian control</b> (lbr-stack twist_controller, ROS domain {a.domain})")
    lay.addWidget(title)
    status = QLabel("—")
    status.setStyleSheet("font-size: 16px; font-weight: bold; padding: 6px;")
    lay.addWidget(status)
    info = QLabel("—")
    info.setStyleSheet("font-family: 'DejaVu Sans Mono'; font-size: 13px;")
    info.setTextFormat(Qt.RichText)
    lay.addWidget(info)
    mode_row = QHBoxLayout()
    b_twist = QPushButton("Switch to Cartesian (twist_controller)")
    b_joint = QPushButton("Back to joint position (mirror)")
    mode_row.addWidget(b_twist)
    mode_row.addWidget(b_joint)
    lay.addLayout(mode_row)
    spd_row = QHBoxLayout()
    spd_row.addWidget(QLabel("Speed"))
    speed = QComboBox()
    speed.addItems(["5 mm/s, 2°/s", "10 mm/s, 4°/s", "20 mm/s, 6°/s", "40 mm/s, 10°/s"])
    speed.setCurrentIndex(0)
    spd_row.addWidget(speed)
    spd_row.addStretch()
    lay.addLayout(spd_row)
    grid = QGridLayout()
    held = dict(v=np.zeros(3), w=np.zeros(3))
    for r, (axis, name) in enumerate(((0, "X"), (1, "Y"), (2, "Z"))):
        for c, sgn in enumerate((-1, 1)):
            b = QPushButton(f"{'−' if sgn < 0 else '+'}{name}  (base)")
            b.setMinimumHeight(40)
            b.setFocusPolicy(Qt.NoFocus)
            b.pressed.connect(lambda ax=axis, s=sgn: held.update(v=np.eye(3)[ax] * s, w=np.zeros(3)))
            b.released.connect(lambda: held.update(v=np.zeros(3), w=np.zeros(3)))
            grid.addWidget(b, r, c)
            b2 = QPushButton(f"{'−' if sgn < 0 else '+'}R{name.lower()}  (tool)")
            b2.setMinimumHeight(40)
            b2.setFocusPolicy(Qt.NoFocus)
            b2.pressed.connect(lambda ax=axis, s=sgn: held.update(v=np.zeros(3), w=np.eye(3)[ax] * s))
            b2.released.connect(lambda: held.update(v=np.zeros(3), w=np.zeros(3)))
            grid.addWidget(b2, r, c + 2)
    lay.addWidget(QLabel("Hold a button to move; release to stop. Linear: robot base frame; rotation: about the tool's own axes."))
    lay.addLayout(grid)
    go_row = QHBoxLayout()
    go_row.addWidget(QLabel("Go to offset (mm, base):"))
    spins = []
    for name in "XYZ":
        s = QDoubleSpinBox()
        s.setRange(-300, 300)
        s.setDecimals(0)
        s.setSingleStep(10)
        s.setPrefix(f"{name} ")
        spins.append(s)
        go_row.addWidget(s)
    b_plan = QPushButton("Check")
    b_go = QPushButton("Go")
    b_stop = QPushButton("STOP (Esc)")
    b_stop.setStyleSheet("background: #8b1e2d; color: white; font-weight: bold;")
    for b in (b_plan, b_go, b_stop):
        go_row.addWidget(b)
    lay.addLayout(go_row)
    plan_lbl = QLabel("")
    plan_lbl.setWordWrap(True)
    lay.addWidget(plan_lbl)
    win.setCentralWidget(root)
    win.resize(980, 560)

    run = dict(goal=None, checked=None, msg="", ctrl={}, ctrl_t=-1e9, switching=False, note=None, mode0=None)

    def speeds():
        lin = (0.005, 0.01, 0.02, 0.04)[speed.currentIndex()]
        ang = math.radians((2, 4, 6, 10)[speed.currentIndex()])
        return lin, ang

    def snapshot():
        with lock:
            return dict(st)

    def mirror_armed():
        m = st.get("mirror")
        return bool(m and m.get("armed"))

    def switch(to_twist):
        if run["switching"]:
            return
        if mirror_armed():
            plan_lbl.setText("Disarm the mirror first (its joint-position stream would fight the twist controller).")
            return
        if not to_twist:
            if run["ctrl"].get("twist_controller") != "active":
                plan_lbl.setText("twist_controller is not active: nothing to switch back from.")
                return
            stop()
            run["switching"] = True
            plan_lbl.setText("Switching back: the arm comes to rest, then the joint-position controller gets the "
                             "current pose ...")

            def worker():
                def get_q():
                    s = snapshot()
                    return s["q"], time.monotonic() - s["t_q"]
                try:
                    ok, msg = hand_over_to_joint_position(
                        call, controllers, get_q,
                        lambda q: pub_jp.publish(LBRJointPositionCommand(joint_position=[float(x) for x in q])),
                        pub_jp.get_subscription_count, log=lambda t: print(t, flush=True))
                    run["note"] = msg
                finally:
                    run["switching"] = False
                    run["ctrl_t"] = -1e9
            threading.Thread(target=worker, daemon=True).start()
            return
        s = snapshot()
        if s["mode"] == 2 and time.monotonic() - s["t_fri"] < 1.0:
            ans = QMessageBox.question(
                win, "AUT mode",
                "The robot is in AUT: it moves as soon as you hold a button or press Go, without the enabling "
                "switch.\n\nKeep the emergency stop within reach and the cell clear.\n\nSwitch to Cartesian control?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if ans != QMessageBox.Yes:
                plan_lbl.setText("cancelled")
                return
        ctrl = controllers()
        if not ctrl:
            plan_lbl.setText("controller_manager not reachable: is the driver running in this ROS domain?")
            return
        if ctrl.get("twist_controller") == "active":       # e.g. the window was restarted: a STRICT switch would fail
            run["ctrl_t"] = -1e9
            run["mode0"] = snapshot()["mode"]
            plan_lbl.setText("twist_controller was already active")
            return
        if "twist_controller" not in ctrl:
            call("load", LoadController.Request(name="twist_controller"))
            call("configure", ConfigureController.Request(name="twist_controller"))
        elif ctrl["twist_controller"] == "unconfigured":
            call("configure", ConfigureController.Request(name="twist_controller"))
        act = ["twist_controller"]
        deact = [n for n in ("lbr_joint_position_command_controller", "forward_position_controller",
                             "joint_trajectory_controller") if ctrl.get(n) == "active"]
        r = call("switch", SwitchController.Request(activate_controllers=act, deactivate_controllers=deact,
                                                     strictness=SwitchController.Request.STRICT))
        run["ctrl_t"] = -1e9
        run["mode0"] = snapshot()["mode"]
        plan_lbl.setText(("switched: " + ", ".join(act) + " active") if (r and r.ok) else "switch failed")

    b_twist.clicked.connect(lambda: switch(True))
    b_joint.clicked.connect(lambda: switch(False))

    def offset():
        return np.array([s.value() for s in spins]) / 1000.0

    def check():
        s = snapshot()
        if s["q"] is None:
            plan_lbl.setText("no joint states")
            return False
        ok, msg, _ = sup.simulate_line(s["q"], offset(), speed=speeds()[0])
        run["checked"] = (tuple(offset()), ok)
        plan_lbl.setText(msg)
        return ok

    def go():
        if run["ctrl"].get("twist_controller") != "active":
            plan_lbl.setText("Switch to Cartesian (twist_controller) first.")
            return
        if np.linalg.norm(offset()) < 0.001 or not check():
            return
        s = snapshot()
        p0, R0 = sup.P.fk(s["q"])
        run["goal"] = (p0, R0, p0 + offset())
        plan_lbl.setText(plan_lbl.text() + "  → running")

    def stop():
        run["goal"] = None
        held.update(v=np.zeros(3), w=np.zeros(3))
        pub.publish(Twist())
        plan_lbl.setText("STOPPED")

    b_plan.clicked.connect(check)
    b_go.clicked.connect(go)
    b_stop.clicked.connect(stop)
    win.keyPressEvent = lambda e: stop() if e.key() == Qt.Key_Escape else None

    def tick():
        now = time.monotonic()
        if now - run["ctrl_t"] > 1.0:
            run["ctrl_t"] = now
            threading.Thread(target=lambda: run.update(ctrl=controllers()), daemon=True).start()
        s = snapshot()
        twist_active = run["ctrl"].get("twist_controller") == "active"
        if run["note"]:
            plan_lbl.setText(run["note"])
            run["note"] = None
        reason = None
        if s["q"] is None or now - s["t_q"] > 0.25:
            reason = "no fresh joint states"
        elif now - s["t_fri"] < 1.0 and s["fri"] != COMMANDING_ACTIVE:
            reason = f"FRI session {FRI.get(s['fri'], s['fri'])}"
        elif twist_active and run["mode0"] is not None and now - s["t_fri"] < 1.0 and s["mode"] != run["mode0"]:
            reason = "operating mode changed"
        elif run["switching"]:
            reason = "switching back to joint position"
        lin, ang = speeds()
        v = np.zeros(3)
        w_base = np.zeros(3)
        label = "idle"
        if reason is None and s["q"] is not None:
            q = np.asarray(s["q"], float)
            p, R = sup.P.fk(q)
            if run["goal"] is not None:
                p0, R0, target = run["goal"]
                v, w_base, done = Supervisor.line_step(p, R, p0, R0, target, lin)
                if done:
                    run["goal"] = None
                    plan_lbl.setText("reached the target")
            elif np.any(held["v"]) or np.any(held["w"]):
                v = held["v"] * lin
                w_tool = held["w"] * ang
                w_base = R @ w_tool
            v, w_base, label = sup.gate(q, v, w_base)
            if label.startswith("BLOCKED"):
                run["goal"] = None
        else:
            label = "STOPPED: " + reason if reason else "idle"
            run["goal"] = None
        if twist_active:
            msg = Twist()
            if reason is None and s["q"] is not None:
                R = sup.P.fk(np.asarray(s["q"], float))[1]
                vt, wt = R.T @ v, R.T @ w_base           # twist_controller expects the twist in the tip frame
                msg.linear.x, msg.linear.y, msg.linear.z = (float(x) for x in vt)
                msg.angular.x, msg.angular.y, msg.angular.z = (float(x) for x in wt)
            try:
                pub.publish(msg)                          # zeros keep the controller alive while idle
            except Exception:
                timer.stop()
                app.quit()
                return
        if s["q"] is not None:
            pq = sup.P.fk(np.asarray(s["q"], float))[0]
            log_f.write(f"{now - t_log0:.3f},{int(twist_active)}," + ",".join(f"{x:.6f}" for x in s["q"]) + ","
                        + ",".join(f"{x:.5f}" for x in pq) + "," + ",".join(f"{x:.5f}" for x in (*v, *w_base))
                        + "," + label.replace(",", ";") + "\n")
        colour = ("#b00020" if label.startswith(("BLOCKED", "STOPPED")) else
                  ("#0a7a3d" if label.startswith("moving") else "#333"))
        status.setText(("" if twist_active else "[twist_controller not active] ") + label)
        status.setStyleSheet(f"font-size: 16px; font-weight: bold; padding: 6px; color: {colour};")
        if s["q"] is not None:
            q = np.asarray(s["q"], float)
            m = sup.P.metrics(q)
            p, R = sup.P.fk(q)
            rows = [f"TCP  x {p[0]*1000:7.1f}  y {p[1]*1000:7.1f}  z {p[2]*1000:7.1f} mm",
                    f"joints (deg)  " + "  ".join(f"A{i+1} {math.degrees(x):6.1f}" for i, x in enumerate(q)),
                    f"to limit (deg) " + "  ".join(f"A{i+1} {x:5.0f}" for i, x in enumerate(m['margin_deg'])),
                    f"min margin {m['min_margin_deg']:.0f}° (A{m['worst_joint']}, needs {sup.L.min_margin_deg:.0f})   "
                    f"σpos {m['sigma_pos']:.3f} (needs {sup.L.min_sigma_pos})   σ {m['sigma_full']:.3f} (needs {sup.L.min_sigma_full})",
                    f"FRI {FRI.get(s['fri'], '—') if now - s['t_fri'] < 1 else 'no /lbr/state'}   mode {MODES.get(s['mode'], '—') if now - s['t_fri'] < 1 else '—'}   "
                    f"mirror {'ARMED' if mirror_armed() else 'not armed'}   controllers: "
                    + ", ".join(f"{k}={v}" for k, v in run["ctrl"].items() if 'broadcaster' not in k)]
            info.setText("<br>".join(r.replace("  ", "&nbsp;&nbsp;") for r in rows))

    timer = QTimer()
    timer.timeout.connect(tick)
    timer.start(20)

    def on_app_state(state):
        # a held button whose release goes to another window would keep moving: stop on focus loss
        if state != Qt.ApplicationActive and (run["goal"] is not None or np.any(held["v"]) or np.any(held["w"])):
            stop()
            plan_lbl.setText("STOPPED: the window lost focus")
    app.applicationStateChanged.connect(on_app_state)
    import signal

    def _quit(*_):
        try:
            pub.publish(Twist())          # stop the robot first
        except Exception:
            pass
        timer.stop()
        app.quit()
    signal.signal(signal.SIGINT, _quit)
    signal.signal(signal.SIGTERM, _quit)
    def _close_event(e):                  # Qt needs None back from closeEvent (a lambda's tuple made sip complain)
        _quit()
        e.accept()
    win.closeEvent = _close_event
    win.show()
    code = app.exec_()
    try:
        pub.publish(Twist())
    except Exception:
        pass
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
