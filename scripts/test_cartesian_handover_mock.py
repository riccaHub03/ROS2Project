#!/usr/bin/env python3
"""Switching twist_controller -> lbr_joint_position_command_controller on lbr-stack mock hardware with FRI state
(scripts/twist_mock.sh, ROS domain 79).

lbr-stack's joint-position controller keeps the last /lbr/command/joint_position message, also while inactive. The
mirror leaves one there when it is disarmed (the pose at that moment). This test leaves such a stale command, moves
30 mm with the twist controller, then switches back
  A) plainly (the old window did this): the joints jump back to the stale pose;
  B) with cartesian_jog.hand_over_to_joint_position: the current pose is handed over first, no jump.
"""
import sys
import time

import numpy as np
import rclpy
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
from geometry_msgs.msg import Twist
from lbr_fri_idl.msg import LBRJointPositionCommand
from rclpy.node import Node
from sensor_msgs.msg import JointState

from medrob_lab_demos.cartesian_jog import Supervisor, hand_over_to_joint_position
from medrob_lab_demos.cartesian_planner import Limits, SafeCartesianPlanner
from medrob_lab_demos.sim_to_real_mirror import _pick
from medrob_lab_demos.twin_control import load_twin_kinematics

kin, _ = load_twin_kinematics()
print("", flush=True)
sup = Supervisor(SafeCartesianPlanner(kin, Limits()))
rclpy.init(domain_id=int(sys.argv[1]) if len(sys.argv) > 1 else 79)
node = Node("test_cartesian_handover")
st = {"q": None, "t": -1e9}


def on_js(m):
    q = _pick(m)
    if q is not None:
        st.update(q=np.asarray(q, float), t=time.monotonic())


node.create_subscription(JointState, "/lbr/joint_states", on_js, 10)
pub = node.create_publisher(Twist, "/lbr/command/twist", 1)
pub_jp = node.create_publisher(LBRJointPositionCommand, "/lbr/command/joint_position", 1)
cm = "/lbr/controller_manager"
cli = dict(list=node.create_client(ListControllers, cm + "/list_controllers"),
           load=node.create_client(LoadController, cm + "/load_controller"),
           configure=node.create_client(ConfigureController, cm + "/configure_controller"),
           switch=node.create_client(SwitchController, cm + "/switch_controller"))


def spin(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.005)


def call(name, req, timeout=4.0):
    c = cli[name]
    if not c.wait_for_service(timeout_sec=2.0):
        return None
    fut = c.call_async(req)
    end = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
    return fut.result() if fut.done() else None


def controllers():
    r = call("list", ListControllers.Request())
    return {} if r is None else {c.name: c.state for c in r.controller}


def get_q():
    spin(0.03)
    return st["q"], time.monotonic() - st["t"]


def ensure(name):
    c = controllers()
    if name not in c:
        call("load", LoadController.Request(name=name))
        call("configure", ConfigureController.Request(name=name))
    elif c[name] == "unconfigured":
        call("configure", ConfigureController.Request(name=name))


def switch(act, deact):
    r = call("switch", SwitchController.Request(activate_controllers=act, deactivate_controllers=deact,
                                                strictness=SwitchController.Request.STRICT))
    return bool(r and r.ok)


def to_twist():
    ensure("twist_controller")
    c = controllers()
    deact = [n for n in ("lbr_joint_position_command_controller",) if c.get(n) == "active"]
    if c.get("twist_controller") != "active":
        assert switch(["twist_controller"], deact), "switch to twist failed"


def move_up(dz=0.03, speed=0.02):
    q = st["q"]
    p0, R0 = sup.P.fk(q)
    target = p0 + np.array([0.0, 0.0, dz])
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15:
        spin(0.02)
        p, R = sup.P.fk(st["q"])
        v, w, done = Supervisor.line_step(p, R, p0, R0, target, speed)
        if done:
            break
        v, w, _ = sup.gate(st["q"], v, w)
        m = Twist()
        m.linear.x, m.linear.y, m.linear.z = (float(x) for x in R.T @ v)
        m.angular.x, m.angular.y, m.angular.z = (float(x) for x in R.T @ w)
        pub.publish(m)
    for _ in range(10):
        pub.publish(Twist())
        spin(0.02)
    return float(np.linalg.norm(sup.P.fk(st["q"])[0] - p0)) * 1000


def keep_zero_twist(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        pub.publish(Twist())
        spin(0.02)


spin(2.0)
assert st["q"] is not None, "no joint states in this domain"
print("controllers:", {k: v for k, v in controllers().items() if "broadcaster" not in k})
ensure("lbr_joint_position_command_controller")
to_twist()
keep_zero_twist(0.5)
for case in ("A plain switch", "B hand-over"):
    if case.startswith("B"):
        to_twist()
        keep_zero_twist(0.5)
    q_stale = st["q"].copy()
    for _ in range(5):                                # what the mirror leaves when it is disarmed
        pub_jp.publish(LBRJointPositionCommand(joint_position=[float(x) for x in q_stale]))
        spin(0.02)
    moved = move_up()
    keep_zero_twist(0.4)
    q_before = st["q"].copy()
    if case.startswith("A"):
        ok = switch(["lbr_joint_position_command_controller"], ["twist_controller"])
        msg = "plain switch " + ("ok" if ok else "failed")
    else:
        import threading
        stop_zero = threading.Event()

        def zeros():                                  # the window keeps sending a zero twist meanwhile
            while not stop_zero.is_set():
                pub.publish(Twist())
                time.sleep(0.02)
        th = threading.Thread(target=zeros, daemon=True)
        th.start()
        ok, msg = hand_over_to_joint_position(call, controllers, get_q,
                                              lambda q: pub_jp.publish(LBRJointPositionCommand(
                                                  joint_position=[float(x) for x in q])),
                                              pub_jp.get_subscription_count)
        stop_zero.set()
    spin(0.5)
    q_after = st["q"].copy()
    jump = np.degrees(np.max(np.abs(q_after - q_before)))
    back = np.linalg.norm(sup.P.fk(q_after)[0] - sup.P.fk(q_before)[0]) * 1000
    print(f"{case}: moved {moved:.1f} mm up with twist; {msg}; at the switch the joints moved {jump:.2f}° "
          f"(TCP {back:.1f} mm)")
print("controllers:", {k: v for k, v in controllers().items() if "broadcaster" not in k})
node.destroy_node()
rclpy.shutdown()
