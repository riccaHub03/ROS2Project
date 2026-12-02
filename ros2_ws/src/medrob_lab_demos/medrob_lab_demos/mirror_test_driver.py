"""Scripted check of the mirror on mock hardware: align, arm, move the twin through four joint goals, disarm.

Goal 3 asks for +0.6 rad on A1, beyond the +/-0.35 rad box, to show the amplitude clamp.

    ros2 run medrob_lab_demos mirror_test_driver --sim-domain 87 --robot-domain 77
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .mirror_core import JOINT_NAMES
from .sim_to_real_mirror import _pick

OFFSETS = [
    ("g1 small multi-joint", [0.20, 0.0, 0.0, 0.25, 0.0, 0.0, 0.30]),
    ("g2 opposite direction", [-0.20, 0.15, 0.0, -0.10, 0.0, 0.20, -0.30]),
    ("g3 beyond the box (A1 +0.6 rad)", [0.60, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    ("g4 back to the armed pose", [0.0] * 7),
]


class Driver:
    def __init__(self, sim: Node, robot: Node):
        self.sim, self.robot = sim, robot
        self.q_sim = self.q_robot = None
        self.status = {}
        self.events = []
        sim.create_subscription(JointState, "/lbr/joint_states", self._sim_state, 10)
        sim.create_subscription(String, "/lbr_tutorial/status", self._sim_status, 10)
        self.pub_goal = sim.create_publisher(JointState, "/lbr_tutorial/joint_goal", 10)
        robot.create_subscription(JointState, "/lbr/joint_states", self._robot_state, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        robot.create_subscription(String, "/mirror/status", self._status, latched)
        self.cli_arm = robot.create_client(SetBool, "/mirror/arm")
        self.cli_align = robot.create_client(Trigger, "/mirror/align")

    def _sim_state(self, msg):
        q = _pick(msg)
        if q is not None:
            self.q_sim = q

    def _robot_state(self, msg):
        q = _pick(msg)
        if q is not None:
            self.q_robot = q

    def _sim_status(self, msg):
        self.events.append(msg.data)

    def _status(self, msg):
        self.status = json.loads(msg.data)

    def wait(self, cond, timeout, what):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return
            time.sleep(0.05)
        raise TimeoutError(f"timed out waiting for {what}; last mirror status {self.status}")

    def call(self, client, request, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f"service {client.srv_name} not available")
        future = client.call_async(request)
        self.wait(future.done, timeout, client.srv_name)
        return future.result()

    def send_goal(self, goal, name, tries=10):
        """Publish a joint goal to the twin; the tutorial node rejects goals while busy, so retry those."""
        for _ in range(tries):
            seen = len(self.events)
            self.pub_goal.publish(JointState(name=list(JOINT_NAMES), position=[float(x) for x in goal]))
            end = time.monotonic() + 3.0
            while time.monotonic() < end:
                for raw in self.events[seen:]:
                    try:
                        event = json.loads(raw).get("event")
                    except (json.JSONDecodeError, AttributeError):
                        continue
                    if event == "accepted":
                        return
                    if event == "rejected":
                        print(f"{name}: rejected by the twin ({raw[:120]}), retrying")
                        end = 0.0
                        break
                time.sleep(0.05)
            time.sleep(1.5)
        raise RuntimeError(f"the twin did not accept {name}")

    def run(self) -> dict:
        self.wait(lambda: self.status.get("robot_state_fresh") and self.status.get("sim_state_fresh"), 90,
                  "fresh robot and sim joint states")
        print("both sides alive; gap", self.status.get("twin_gap_rad"))
        res = self.call(self.cli_align, Trigger.Request())
        print("align:", res.success, res.message)
        # The mirror refuses to arm until the twin's align trajectory has finished: retry until it accepts.
        end = time.monotonic() + 90
        while True:
            res = self.call(self.cli_arm, SetBool.Request(data=True))
            if res.success or time.monotonic() > end:
                break
            time.sleep(0.5)
        print("arm:", res.success, res.message)
        if not res.success:
            raise RuntimeError(res.message)
        q0 = self.q_robot.copy()
        report = dict(q0=q0.tolist(), goals=[])
        for name, offset in OFFSETS:
            goal = q0 + np.array(offset)
            t0 = time.monotonic()
            self.send_goal(goal, name)
            self.wait(lambda: self.q_sim is not None and np.max(np.abs(self.q_sim - goal)) < 2e-3, 40,
                      f"sim to reach {name}")
            time.sleep(2.5)
            report["goals"].append(dict(name=name, offset=offset, sim_reached_s=round(time.monotonic() - t0, 2),
                                        robot_final=self.q_robot.tolist(), sim_final=self.q_sim.tolist(),
                                        armed=self.status.get("armed")))
            print(f"{name}: sim reached; robot-sim max diff {np.max(np.abs(self.q_robot - self.q_sim)):.3f} rad; "
                  f"armed={self.status.get('armed')}")
        self.call(self.cli_arm, SetBool.Request(data=False))
        time.sleep(0.5)
        report["final_status"] = self.status
        report["sim_events"] = self.events[-20:]
        return report


def main(argv=None) -> None:
    argv = sys.argv if argv is None else argv
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim-domain", type=int, default=87)
    parser.add_argument("--robot-domain", type=int, default=77)
    parser.add_argument("--report", default="")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv)[1:])
    ctx_s, ctx_r = Context(), Context()
    rclpy.init(args=argv, context=ctx_s, domain_id=args.sim_domain)
    rclpy.init(args=argv, context=ctx_r, domain_id=args.robot_domain)
    sim, robot = Node("mirror_test_driver_sim", context=ctx_s), Node("mirror_test_driver", context=ctx_r)
    driver = Driver(sim, robot)
    executors, threads = [], []
    for node, ctx in ((sim, ctx_s), (robot, ctx_r)):
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        executors.append(ex)
        threads.append(th)
    code = 0
    try:
        report = driver.run()
        if args.report:
            with open(args.report, "w") as f:
                json.dump(report, f, indent=1)
        print("DRIVER DONE")
    except (TimeoutError, RuntimeError) as error:
        print("DRIVER FAILED:", error)
        code = 1
    finally:
        for ex in executors:
            ex.shutdown(timeout_sec=1.0)
        for th in threads:
            th.join(timeout=2.0)
        sim.destroy_node()
        robot.destroy_node()
        for ctx in (ctx_s, ctx_r):
            if ctx.ok():
                rclpy.shutdown(context=ctx)
    sys.exit(code)


if __name__ == "__main__":
    main()
