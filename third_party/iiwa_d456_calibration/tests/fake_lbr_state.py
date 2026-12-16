#!/usr/bin/env python3
"""Publish a fake /lbr/state (lbr-stack mock hardware has none) to test the operating-mode interlock.
  python3 tests/fake_lbr_state.py --mode AUT                          # COMMANDING_ACTIVE in AUT
  python3 tests/fake_lbr_state.py --mode AUT --switch-after 8 --to T1  # mode changes after 8 s"""
import argparse
import time

import rclpy
from lbr_fri_idl.msg import LBRState
from rclpy.node import Node

MODES = {"T1": 0, "T2": 1, "AUT": 2}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", default="AUT", choices=MODES)
    ap.add_argument("--session", type=int, default=4)
    ap.add_argument("--switch-after", type=float, default=0.0, help="seconds; 0 = never")
    ap.add_argument("--to", default="T1", choices=MODES)
    a = ap.parse_args()
    rclpy.init()
    node = Node("fake_lbr_state")
    pub = node.create_publisher(LBRState, "/lbr/state", 10)
    t0 = time.monotonic()
    switched = [False]

    def tick():
        msg = LBRState()
        msg.session_state = a.session
        mode = a.mode
        if a.switch_after and time.monotonic() - t0 > a.switch_after:
            mode = a.to
            if not switched[0]:
                switched[0] = True
                print(f"fake_lbr_state: mode {a.mode} -> {a.to}", flush=True)
        msg.operation_mode = MODES[mode]
        pub.publish(msg)

    node.create_timer(0.01, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
