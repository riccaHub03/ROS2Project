#!/usr/bin/env python3
"""Read-only status probe for the one-click hand-eye wizard (scripts/handeye_wizard.sh). Never commands the robot.
  python3 scripts/wizard_probe.py camera [--timeout 40]   # colour frames? -> 'CAMERA <w>x<h> <Hz> <frame>' (exit 0) or exit 2
  python3 scripts/wizard_probe.py robot [--timeout 600]   # waits for FRI COMMANDING_ACTIVE -> 'ROBOT <session> <mode>'
  python3 scripts/wizard_probe.py joints                  # current joint angles in degrees -> 'JOINTS a1 ... a7'
  python3 scripts/wizard_probe.py controllers [--timeout 30]   # waits until lbr_joint_position_command_controller is
                                                          # active -> 'CONTROLLERS_OK', or 'TWIST_ACTIVE' /
                                                          # 'JOINT_CTRL_INACTIVE' / 'NO_CONTROLLER_MANAGER' (exit 2)
The controller check calls the controller manager's service directly: on 2026-12-03 the ros2 CLI's daemon was left
with an invalid context, and every 'ros2 control list_controllers' failed with '!rclpy.ok()'.
Status lines while waiting are in Chinese (the wizard shows them to the operator)."""
from __future__ import annotations

import argparse
import math
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState

try:
    from lbr_fri_idl.msg import LBRState
except ImportError:
    LBRState = None

JOINTS = [f"lbr_A{i}" for i in range(1, 8)]
SESSIONS = {0: "IDLE", 1: "MONITORING_WAIT", 2: "MONITORING_READY", 3: "COMMANDING_WAIT", 4: "COMMANDING_ACTIVE"}
MODES = {0: "T1", 1: "T2", 2: "AUT"}


class Probe(Node):
    def __init__(self, what: str):
        super().__init__(f"wizard_probe_{what}")
        self.lock = threading.Lock()
        self.color_t: list[float] = []
        self.info: CameraInfo | None = None
        self.q: list[float] | None = None
        self.q_t = 0.0
        self.session: int | None = None
        self.mode: int | None = None
        self.state_t = 0.0
        if what == "camera":
            self.create_subscription(Image, "/camera/camera/color/image_raw", self._img, qos_profile_sensor_data)
            self.create_subscription(CameraInfo, "/camera/camera/color/camera_info", self._info, qos_profile_sensor_data)
        elif what in ("robot", "joints"):
            self.create_subscription(JointState, "/lbr/joint_states", self._js, 10)
            if LBRState is not None:
                self.create_subscription(LBRState, "/lbr/state", self._state, 10)

    def _img(self, msg: Image) -> None:
        with self.lock:
            self.color_t.append(time.monotonic())
            self.color_t = self.color_t[-60:]

    def _info(self, msg: CameraInfo) -> None:
        self.info = msg

    def _js(self, msg: JointState) -> None:
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in JOINTS):
            with self.lock:
                self.q, self.q_t = [msg.position[idx[n]] for n in JOINTS], time.monotonic()

    def _state(self, msg) -> None:
        with self.lock:
            self.session, self.mode, self.state_t = int(msg.session_state), int(msg.operation_mode), time.monotonic()


def wait_camera(p: Probe, timeout: float) -> int:
    end, last = time.monotonic() + timeout, 0.0
    while time.monotonic() < end:
        with p.lock:
            ts = list(p.color_t)
        if p.info is not None and len(ts) >= 10:
            rate = (len(ts) - 1) / max(ts[-1] - ts[0], 1e-3)
            print(f"CAMERA {p.info.width}x{p.info.height} {rate:.1f} {p.info.header.frame_id}", flush=True)
            return 0
        if time.monotonic() - last > 5:
            last = time.monotonic()
            print(f"  等相机画面 ... 已收到 {len(ts)} 帧", flush=True)
        time.sleep(0.2)
    print("NO_CAMERA: 没收到 /camera/camera/color/image_raw", flush=True)
    return 2


def wait_robot(p: Probe, timeout: float) -> int:
    t0 = time.monotonic()
    end, last, hinted = t0 + timeout, 0.0, False
    while time.monotonic() < end:
        now = time.monotonic()
        with p.lock:
            q_fresh = p.q is not None and now - p.q_t < 0.5
            st_fresh = p.session is not None and now - p.state_t < 1.0
            session, mode = p.session, p.mode
        if q_fresh and st_fresh and session == 4:
            print(f"ROBOT {SESSIONS[session]} {MODES.get(mode, mode)}", flush=True)
            return 0
        if now - last > 5:
            last = now
            if not st_fresh:
                print(f"  {now - t0:4.0f} s：还没收到 /lbr/state（驱动在等控制柜的心跳：smartPAD 上启动 LBRServer 并按一次 Start）",
                      flush=True)
            else:
                print(f"  {now - t0:4.0f} s：FRI {SESSIONS.get(session, session)}，模式 {MODES.get(mode, mode)}，"
                      f"关节状态{'正常' if q_fresh else '没有'}；等 COMMANDING_ACTIVE（smartPAD 上按一次 Start）", flush=True)
        if not hinted and now - t0 > 90 and not st_fresh:
            hinted = True
            print("  提示：一直等不到心跳时，依次查：ping 192.168.10.10 通不通；LBRServer 选的 IP 是不是 192.168.10.11；"
                  "防火墙规则加过没有（sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp）", flush=True)
        time.sleep(0.2)
    print("NO_ROBOT: 等不到 COMMANDING_ACTIVE", flush=True)
    return 2


def read_joints(p: Probe, timeout: float) -> int:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        with p.lock:
            q = p.q
        if q is not None:
            print("JOINTS " + " ".join(f"{math.degrees(v):.2f}" for v in q), flush=True)
            return 0
        time.sleep(0.1)
    print("NO_JOINTS: 没收到 /lbr/joint_states", flush=True)
    return 2


def wait_controllers(p: Probe, timeout: float) -> int:
    from controller_manager_msgs.srv import ListControllers
    cli = p.create_client(ListControllers, "/lbr/controller_manager/list_controllers")
    start = time.monotonic()
    end, last_note, states = start + timeout, start, None
    while time.monotonic() < end:
        if cli.wait_for_service(timeout_sec=1.0):
            fut = cli.call_async(ListControllers.Request())
            t_call = time.monotonic()
            while not fut.done() and time.monotonic() - t_call < 5.0:
                time.sleep(0.05)
            if fut.done() and fut.result() is not None:
                states = {c.name: c.state for c in fut.result().controller}
                if (states.get("twist_controller") == "active"
                        or states.get("lbr_joint_position_command_controller") == "active"):
                    break
        if time.monotonic() - last_note > 5.0:
            last_note = time.monotonic()
            print(f"  等关节位置控制器激活（{time.monotonic() - start:.0f} s；驱动窗口出现 "
                  f"'Configured and activated lbr_joint_position_command_controller' 就好了）...", flush=True)
        time.sleep(1.0)
    if states is None:
        print("NO_CONTROLLER_MANAGER: 联系不上 /lbr/controller_manager", flush=True)
        return 2
    for name, state in sorted(states.items()):
        print(f"    {name:42s} {state}", flush=True)
    if states.get("twist_controller") == "active":
        print("TWIST_ACTIVE", flush=True)
        return 2
    if states.get("lbr_joint_position_command_controller") != "active":
        print("JOINT_CTRL_INACTIVE", flush=True)
        return 2
    print("CONTROLLERS_OK", flush=True)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["camera", "robot", "joints", "controllers"])
    ap.add_argument("--timeout", type=float, default=None)
    a = ap.parse_args()
    rclpy.init()
    p = Probe(a.what)
    ex = SingleThreadedExecutor()
    ex.add_node(p)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        if a.what == "camera":
            rc = wait_camera(p, a.timeout or 40)
        elif a.what == "robot":
            rc = wait_robot(p, a.timeout or 600)
        elif a.what == "controllers":
            rc = wait_controllers(p, a.timeout or 30)
        else:
            rc = read_joints(p, a.timeout or 10)
    except KeyboardInterrupt:
        rc = 130
    finally:
        ex.shutdown(timeout_sec=1.0)
        th.join(timeout=2.0)          # stop spinning before the node and the context go away
        p.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
