#!/usr/bin/env python3
"""One-person mirror demo on the real iiwa in T1, where both hands are on the smartPAD.

Start this first. Then, on the smartPAD, start LBRServer and hold the enabling switch and Start. As soon as the robot
is in COMMANDING_ACTIVE the script aligns the twin to the robot, arms the mirror, moves the twin A1 +0.17 rad (about
10 deg) and back, waits for the robot to follow (filtered and rate-limited by sim_to_real_mirror), then disarms.
Releasing the enabling switch stops the robot at any time; the script then stops as well.

    source ~/medrob_iiwa_kit/scripts/env.sh
    python3 ~/medrob_iiwa_kit/scripts/mirror_demo_auto.py          # A1 +0.17 rad and back
    python3 ~/medrob_iiwa_kit/scripts/mirror_demo_auto.py --box    # plus A1 +0.6 rad: the
                                                                                                 # robot stops at +0.35
Needs the twin (lbr_pybullet_ros workbench, ROS domain 87) and sim_to_real_mirror (--robot-domain 30) running.
Reuses the align / arm / goal logic of mirror_test_driver, which was tested on lbr-stack mock hardware.
"""
import argparse
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from medrob_lab_demos import mirror_test_driver as mtd

COMMANDING_ACTIVE = 4


class DemoDriver(mtd.Driver):
    require_fri = True   # False with --mock: lbr-stack's mock hardware publishes no /lbr/state

    def commanding(self) -> bool:
        return not self.require_fri or self.status.get("fri_session_state") == COMMANDING_ACTIVE

    def armed(self) -> bool:
        return bool(self.status.get("armed")) and self.commanding()

    def run_demo(self, offsets, wait_s: float) -> None:
        print("Waiting for the robot: start LBRServer on the smartPAD (10 ms, 192.168.10.11, POSITION_CONTROL, "
              "POSITION), then hold the enabling switch and Start.", flush=True)
        self.wait(lambda: self.status.get("robot_state_fresh") and self.status.get("sim_state_fresh")
                  and self.commanding(), wait_s,
                  "the robot in COMMANDING_ACTIVE with fresh joint states")
        print(f"robot commanding; twin-robot gap {self.status.get('twin_gap_rad')} rad. Aligning the twin ...", flush=True)
        res = self.call(self.cli_align, Trigger.Request())
        print("align:", res.success, res.message, flush=True)
        end = time.monotonic() + 60
        while True:   # the mirror refuses to arm until the twin's align trajectory has ended
            res = self.call(self.cli_arm, SetBool.Request(data=True))
            if res.success or time.monotonic() > end or not self.commanding():
                break
            time.sleep(0.5)
        print("arm:", res.success, res.message, flush=True)
        if not res.success:
            raise RuntimeError(res.message)
        # /mirror/status comes at 5 Hz: wait until it reports the arming, or the next check reads the old status
        self.wait(lambda: bool(self.status.get("armed")), 2.0, "the mirror status to report armed")
        q0 = self.q_robot.copy()
        for name, offset in offsets:
            if not self.armed():
                raise RuntimeError(f"mirror no longer armed (status {self.status}); stopping before '{name}'")
            goal = q0 + np.array(offset)
            print(f"-> {name}", flush=True)
            self.send_goal(goal, name)
            self.wait(lambda: self.q_sim is not None and np.max(np.abs(self.q_sim - goal)) < 2e-3, 40,
                      f"the twin to reach '{name}'")
            time.sleep(3.0)   # the robot follows with a low-pass filter and 0.25 rad/s
            print(f"   twin reached; robot-twin max diff {np.max(np.abs(self.q_robot - self.q_sim)):.3f} rad; "
                  f"armed={self.armed()}", flush=True)
        self.call(self.cli_arm, SetBool.Request(data=False))
        print("disarmed: the robot holds its last command. You can release the enabling switch.", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--sim-domain", type=int, default=87)
    parser.add_argument("--robot-domain", type=int, default=30)
    parser.add_argument("--wait", type=float, default=600.0, help="seconds to wait for the robot to be commanding")
    parser.add_argument("--box", action="store_true", help="also ask A1 +0.6 rad to show the +/-0.35 rad box")
    parser.add_argument("--mock", action="store_true", help="lbr-stack mock hardware (no FRI session state)")
    args = parser.parse_args()
    offsets = [("A1 +0.17 rad", [0.17, 0, 0, 0, 0, 0, 0])]
    if args.box:
        offsets.append(("A1 +0.6 rad (robot stops at +0.35)", [0.60, 0, 0, 0, 0, 0, 0]))
    offsets.append(("back to the armed pose", [0.0] * 7))

    ctx_s, ctx_r = Context(), Context()
    rclpy.init(context=ctx_s, domain_id=args.sim_domain)
    rclpy.init(context=ctx_r, domain_id=args.robot_domain)
    sim = Node("mirror_demo_auto_sim", context=ctx_s)
    robot = Node("mirror_demo_auto", context=ctx_r)
    driver = DemoDriver(sim, robot)
    driver.require_fri = not args.mock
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
        driver.run_demo(offsets, args.wait)
        print("DEMO DONE", flush=True)
    except (TimeoutError, RuntimeError) as error:
        print("DEMO STOPPED:", error, flush=True)
        code = 1
        try:
            if driver.status.get("armed"):
                driver.call(driver.cli_arm, SetBool.Request(data=False))
                print("disarmed", flush=True)
        except (TimeoutError, RuntimeError):
            pass
    except KeyboardInterrupt:
        print("interrupted", flush=True)
        code = 130
    finally:
        for ex in executors:
            ex.shutdown()
        for th in threads:
            th.join(timeout=2.0)
        for node in (sim, robot):
            node.destroy_node()
        for ctx in (ctx_s, ctx_r):
            rclpy.shutdown(context=ctx)
    sys.exit(code)


if __name__ == "__main__":
    main()
