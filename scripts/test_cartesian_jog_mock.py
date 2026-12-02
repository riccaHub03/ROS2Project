#!/usr/bin/env python3
"""Headless check of cartesian_jog's supervisor against lbr-stack's twist_controller on mock hardware with FRI state
(scripts/twist_mock.sh, ROS domain 79): line checks, one closed-loop line, and a jog that must be blocked."""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState

from medrob_lab_demos.cartesian_jog import Supervisor, dpinv
from medrob_lab_demos.cartesian_planner import Limits, SafeCartesianPlanner
from medrob_lab_demos.sim_to_real_mirror import _pick
from medrob_lab_demos.twin_control import load_twin_kinematics

kin, _ = load_twin_kinematics()
print("", flush=True)
sup = Supervisor(SafeCartesianPlanner(kin, Limits()))
rclpy.init(domain_id=int(sys.argv[1]) if len(sys.argv) > 1 else 79)
node = Node("test_cartesian_jog")
st = {"q": None}
node.create_subscription(JointState, "/lbr/joint_states", lambda m: st.update(q=_pick(m)), 10)
pub = node.create_publisher(Twist, "/lbr/command/twist", 1)


def spin(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.005)


def send(v, w, R):
    vt, wt = R.T @ v, R.T @ w
    m = Twist()
    m.linear.x, m.linear.y, m.linear.z = (float(x) for x in vt)
    m.angular.x, m.angular.y, m.angular.z = (float(x) for x in wt)
    pub.publish(m)


spin(2.0)
# make twist_controller the active controller (an earlier hand-over test may have left the joint-position one)
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController


def _call(srv, name, req):
    c = node.create_client(srv, "/lbr/controller_manager/" + name)
    c.wait_for_service(timeout_sec=3.0)
    fut = c.call_async(req)
    end = time.monotonic() + 4
    while not fut.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
    return fut.result()


ctrl = {c.name: c.state for c in _call(ListControllers, "list_controllers", ListControllers.Request()).controller}
if "twist_controller" not in ctrl:
    _call(LoadController, "load_controller", LoadController.Request(name="twist_controller"))
    _call(ConfigureController, "configure_controller", ConfigureController.Request(name="twist_controller"))
if ctrl.get("twist_controller") != "active":
    deact = [n for n in ("lbr_joint_position_command_controller",) if ctrl.get(n) == "active"]
    ok = _call(SwitchController, "switch_controller", SwitchController.Request(
        activate_controllers=["twist_controller"], deactivate_controllers=deact,
        strictness=SwitchController.Request.STRICT)).ok
    print("activated twist_controller:", ok)
    spin(0.5)
q = np.asarray(st["q"], float)
print("start q (deg):", np.degrees(q).round(1).tolist(), "| metrics:",
      {k: (round(v, 3) if isinstance(v, float) else v) for k, v in sup.P.metrics(q).items() if k != "margin_deg"})
for d in ((0, 0.10, 0), (0.15, 0, 0), (0, 0, -0.25), (0, 0.25, -0.1)):
    ok, msg, _ = sup.simulate_line(q, d, speed=0.02)
    print(f"check {d}: {msg}")

# closed-loop line, 20 mm/s
d = np.array([0.0, 0.10, -0.05])
ok, msg, _ = sup.simulate_line(q, d, speed=0.02)
print("execute", d, "->", msg)
if ok:
    p0, R0 = sup.P.fk(q)
    target = p0 + d
    u = d / np.linalg.norm(d)
    dev, t0 = 0.0, time.monotonic()
    while time.monotonic() - t0 < 30:
        spin(0.02)
        q = np.asarray(st["q"], float)
        p, R = sup.P.fk(q)
        v, w, done = Supervisor.line_step(p, R, p0, R0, target, 0.02)
        dev = max(dev, float(np.linalg.norm((p - p0) - np.dot(p - p0, u) * u)) * 1000)
        if done:
            break
        v, w, label = sup.gate(q, v, w)
        send(v, w, R)
    for _ in range(10):
        send(np.zeros(3), np.zeros(3), R)
        spin(0.02)
    q = np.asarray(st["q"], float)
    p, R = sup.P.fk(q)
    print(f"line done in {time.monotonic() - t0:.1f} s: end error {np.linalg.norm(p - target) * 1000:.2f} mm, "
          f"max deviation from the line {dev:.2f} mm, orientation change "
          f"{math.degrees(math.acos(max(-1, min(1, (np.trace(R0 @ R.T) - 1) / 2)))):.2f} deg")

# jog towards the base until the supervisor blocks it
p0, _ = sup.P.fk(q)
direction = -np.array([p0[0], p0[1], 0.0]) / np.linalg.norm(p0[:2])    # horizontally towards the base axis
label, t0 = "", time.monotonic()
while time.monotonic() - t0 < 40:
    spin(0.02)
    q = np.asarray(st["q"], float)
    p, R = sup.P.fk(q)
    v, w, label = sup.gate(q, direction * 0.04, np.zeros(3))
    send(v, w, R)
    if label.startswith("BLOCKED"):
        break
for _ in range(10):
    send(np.zeros(3), np.zeros(3), R)
    spin(0.02)
m = sup.P.metrics(np.asarray(st["q"], float))
p, _ = sup.P.fk(np.asarray(st["q"], float))
print(f"jog towards the base: moved {np.linalg.norm(p - p0) * 1000:.0f} mm, then '{label}'; now min margin "
      f"{m['min_margin_deg']:.1f}° (A{m['worst_joint']}), σpos {m['sigma_pos']:.3f}, σ {m['sigma_full']:.3f}")
# moving back out must be allowed
v, w, label2 = sup.gate(np.asarray(st["q"], float), -direction * 0.04, np.zeros(3))
print("moving back out:", label2)
node.destroy_node()
rclpy.shutdown()
