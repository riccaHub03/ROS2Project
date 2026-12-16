"""ROS 2 side: camera (RealSense via realsense2_camera) and robot (lbr-stack FRI driver) links.

Topics (defaults match `scripts/camera.sh` and lbr-stack's hardware.launch.py):
  /camera/camera/color/image_raw, /camera/camera/color/camera_info,
  /camera/camera/aligned_depth_to_color/image_raw, /tf_static (camera_link -> camera_color_optical_frame)
  /lbr/joint_states, /lbr/state, /lbr/command/joint_position (lbr_joint_position_command_controller)
"""
from __future__ import annotations

import threading
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_msgs.msg import TFMessage

from . import se3

try:
    from lbr_fri_idl.msg import LBRJointPositionCommand, LBRState
except ImportError:      # camera-only scripts work without lbr-stack
    LBRJointPositionCommand = LBRState = None

JOINT_NAMES = [f"lbr_A{i}" for i in range(1, 8)]
COMMANDING_ACTIVE = 4
SESSION_NAMES = {0: "IDLE", 1: "MONITORING_WAIT", 2: "MONITORING_READY", 3: "COMMANDING_WAIT", 4: "COMMANDING_ACTIVE"}
MODE_NAMES = {0: "T1", 1: "T2", 2: "AUT"}


def image_to_numpy(msg: Image) -> np.ndarray:
    if msg.encoding in ("rgb8", "bgr8"):
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        a = a.reshape(msg.height, msg.width, 3)
        return a[..., ::-1].copy() if msg.encoding == "bgr8" else a.copy()
    if msg.encoding in ("mono8", "8UC1"):
        return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width].copy()
    if msg.encoding in ("16UC1", "mono16"):
        a = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        return a.copy()
    raise ValueError(f"unsupported encoding {msg.encoding}")


def stamp_s(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Ros:
    """One node, spun in a background thread."""

    def __init__(self, name: str):
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(name)
        self.exec = MultiThreadedExecutor(num_threads=3)
        self.exec.add_node(self.node)
        self.thread = threading.Thread(target=self.exec.spin, daemon=True)
        self.thread.start()

    def close(self):
        try:
            self.exec.shutdown(timeout_sec=1.0)
            self.thread.join(timeout=2.0)      # stop spinning before the context goes away
            self.node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


class CameraLink:
    def __init__(self, ros: Ros, ns: str = "/camera/camera", depth: bool = True, keep: int = 8):
        n = ros.node
        self.lock = threading.Lock()
        self.color = deque(maxlen=keep)      # (stamp, receive_time, rgb)
        self.depth = deque(maxlen=keep)      # (stamp, receive_time, uint16 mm)
        self.info = None
        self.depth_info = None
        self.tf_static = {}
        self.color_times = deque(maxlen=200)
        self.depth_times = deque(maxlen=200)
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        n.create_subscription(Image, f"{ns}/color/image_raw", self._on_color, qos)
        n.create_subscription(CameraInfo, f"{ns}/color/camera_info", self._on_info, 5)
        if depth:
            n.create_subscription(Image, f"{ns}/aligned_depth_to_color/image_raw", self._on_depth, qos)
            n.create_subscription(CameraInfo, f"{ns}/aligned_depth_to_color/camera_info", self._on_dinfo, 5)
        latched = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        n.create_subscription(TFMessage, "/tf_static", self._on_tf_static, latched)

    def _on_color(self, msg):
        try:
            img = image_to_numpy(msg)
        except ValueError:
            return
        now = time.monotonic()
        with self.lock:
            self.color.append((stamp_s(msg), now, img))
            self.color_times.append(now)

    def _on_depth(self, msg):
        try:
            img = image_to_numpy(msg)
        except ValueError:
            return
        now = time.monotonic()
        with self.lock:
            self.depth.append((stamp_s(msg), now, img))
            self.depth_times.append(now)

    def _on_info(self, msg):
        self.info = msg

    def _on_dinfo(self, msg):
        self.depth_info = msg

    def _on_tf_static(self, msg):
        for t in msg.transforms:
            tr, q = t.transform.translation, t.transform.rotation
            self.tf_static[(t.header.frame_id, t.child_frame_id)] = se3.make_T(
                se3.quat_xyzw_to_R([q.x, q.y, q.z, q.w]), [tr.x, tr.y, tr.z])

    def K_D(self):
        if self.info is None:
            return None, None
        K = np.array(self.info.k, float).reshape(3, 3)
        D = np.array(self.info.d, float) if len(self.info.d) else np.zeros(5)
        return K, D

    def latest(self, after: float = 0.0):
        with self.lock:
            for st, rt, img in reversed(self.color):
                if rt > after:
                    return st, img
        return None, None

    def frames_after(self, t0: float, n: int, timeout: float = 3.0):
        """n colour frames received after monotonic time t0 (plus the closest depth frame of the last one)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                got = [(st, img) for st, rt, img in self.color if rt > t0]
            if len(got) >= n:
                with self.lock:
                    deps = [(st, img) for st, rt, img in self.depth if rt > t0]
                depth = min(deps, key=lambda d: abs(d[0] - got[-1][0]))[1] if deps else None
                return got[:n], depth
            time.sleep(0.01)
        return None, None

    def rate(self, which="color", window=2.0):
        times = list(self.color_times if which == "color" else self.depth_times)
        now = time.monotonic()
        times = [t for t in times if now - t < window]
        return (len(times) - 1) / (times[-1] - times[0]) if len(times) > 2 else 0.0

    def camera_link_from_color(self):
        """T_camera_link_color_optical from realsense2_camera's /tf_static (factory extrinsics), or None."""
        return self._find_chain("camera_link", "camera_color_optical_frame")

    def _find_chain(self, root, leaf):
        # walk parents from the leaf
        parents = {c: (p, T) for (p, c), T in self.tf_static.items()}
        T, cur = np.eye(4), leaf
        for _ in range(10):
            if cur == root:
                return T
            if cur not in parents:
                return None
            p, Tpc = parents[cur]
            T = Tpc @ T
            cur = p
        return None


class RobotLink:
    """lbr-stack driver: joint states, FRI state, and a 100 Hz command streamer with safety checks."""

    def __init__(self, ros: Ros, ns: str = "/lbr", rate_hz: float = 100.0, max_track_err: float = 0.08,
                 stale_s: float = 0.25):
        n = ros.node
        self.lock = threading.Lock()
        self.q = None
        self.q_time = 0.0
        self.q_hist = deque(maxlen=400)
        self.session = None
        self.mode = None
        self.state_time = 0.0
        self.max_track_err, self.stale_s, self.dt = max_track_err, stale_s, 1.0 / rate_hz
        n.create_subscription(JointState, f"{ns}/joint_states", self._on_js, 10)
        if LBRState is not None:
            n.create_subscription(LBRState, f"{ns}/state", self._on_state, 10)
            self.pub = n.create_publisher(LBRJointPositionCommand, f"{ns}/command/joint_position", 1)
        else:
            self.pub = None
        self.segment = None           # (qa, qb, T, t0)
        self.start_mode = None
        self.hold_q = None
        self.fault = None
        self.streaming = False
        self._stop = threading.Event()
        self._thread = None

    def _on_js(self, msg):
        idx = {nm: i for i, nm in enumerate(msg.name)}
        if not all(nm in idx for nm in JOINT_NAMES):
            return
        q = np.array([msg.position[idx[nm]] for nm in JOINT_NAMES])
        now = time.monotonic()
        with self.lock:
            self.q, self.q_time = q, now
            self.q_hist.append((now, q))

    def _on_state(self, msg):
        with self.lock:
            self.session, self.mode, self.state_time = int(msg.session_state), int(msg.operation_mode), time.monotonic()

    def joint_state(self):
        with self.lock:
            return (None if self.q is None else self.q.copy()), self.q_time

    def fresh(self) -> bool:
        return self.q is not None and time.monotonic() - self.q_time < self.stale_s

    def has_fri_state(self) -> bool:
        return self.session is not None and time.monotonic() - self.state_time < 1.0

    def mean_q(self, t0: float, t1: float):
        with self.lock:
            qs = [q for t, q in self.q_hist if t0 <= t <= t1]
        return np.mean(qs, axis=0) if qs else None

    def wait_ready(self, timeout: float, need_fri: bool = True, log=print, state_grace: float = 3.0) -> bool:
        t0 = time.monotonic()
        end = t0 + timeout
        while time.monotonic() < end:
            # Joint states usually arrive before the first /lbr/state: without this grace the operating mode read
            # right after would be 'unknown' and an AUT run would get the plain T1 question instead of the AUT
            # banner and countdown (2026-12-03, wizard mock test under load).
            if need_fri and self.fresh() and not self.has_fri_state() and time.monotonic() - t0 < state_grace:
                time.sleep(0.1)
                continue
            if self.fresh() and (not need_fri or not self.has_fri_state() or self.session == COMMANDING_ACTIVE):
                if need_fri and not self.has_fri_state():
                    log("note: no /lbr/state (mock hardware?): FRI session not checked")
                return True
            time.sleep(0.1)
        return False

    # ------------------------------------------------------------------ streaming
    def start(self):
        if self.pub is None:
            raise RuntimeError("lbr_fri_idl not found: source the lbr-stack workspace")
        q, _ = self.joint_state()
        if q is None:
            raise RuntimeError("no joint states")
        self.hold_q = q.copy()
        self.fault = None
        self.start_mode = self.mode if self.has_fri_state() else None   # a mode change during the run stops it
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.streaming = True

    def abort(self):
        """Hold the current commanded position (ends a running segment where it is)."""
        q = self._command() if self.segment is not None else self.hold_q
        self.segment = None
        self.hold_q = np.array(q, float)

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        self.streaming = False

    def _command(self):
        seg = self.segment
        if seg is None:
            return self.hold_q
        qa, qb, T, t0 = seg
        t = time.monotonic() - t0
        s = 0.5 * (1 - np.cos(np.pi * min(max(t / T, 0.0), 1.0)))
        q = qa + s * (qb - qa)
        if t >= T:
            self.hold_q = qb.copy()
            self.segment = None
        return q

    def _loop(self):
        next_t = time.monotonic()
        while not self._stop.is_set():
            q_meas, t_meas = self.joint_state()
            why = None
            if q_meas is None or time.monotonic() - t_meas > self.stale_s:
                why = "joint states stale (driver stopped or FRI left COMMANDING_ACTIVE)"
            elif self.has_fri_state() and self.session != COMMANDING_ACTIVE:
                why = (f"FRI session {SESSION_NAMES.get(self.session, self.session)} "
                       "(T1: enabling switch / Start released; AUT: STOP key or emergency stop?)")
            elif self.start_mode is not None and self.has_fri_state() and self.mode != self.start_mode:
                why = (f"operating mode changed {MODE_NAMES.get(self.start_mode, self.start_mode)} -> "
                       f"{MODE_NAMES.get(self.mode, self.mode)}")
            q_cmd = self._command()
            if why is None and np.max(np.abs(q_cmd - q_meas)) > self.max_track_err:
                why = f"tracking error {np.max(np.abs(q_cmd - q_meas)):.3f} rad > {self.max_track_err}"
            if why:
                self.fault = why
                self.segment = None
                break
            self.pub.publish(LBRJointPositionCommand(joint_position=[float(x) for x in q_cmd]))
            next_t += self.dt
            time.sleep(max(0.0, next_t - time.monotonic()))
        self.streaming = False

    def move_to(self, q_target, duration: float, settle: float = 0.0, tol: float = 0.01, timeout_extra=5.0,
                tick=None):
        """Blocking cosine move from the current command to q_target. tick() is called about every 10 ms
        (window refresh); if it returns False the move is aborted. -> (ok, message)."""
        if not self.streaming:
            return False, self.fault or "not streaming"
        qa = self.hold_q.copy()
        self.segment = (qa, np.asarray(q_target, float), float(duration), time.monotonic())
        end = time.monotonic() + duration + settle + timeout_extra
        while time.monotonic() < end:
            if self.fault:
                return False, self.fault
            if tick is not None and tick() is False:
                self.abort()
                return False, "aborted by the user"
            if self.segment is None:
                break
            time.sleep(0.01)
        t_reached = time.monotonic()
        while time.monotonic() < t_reached + settle:
            if self.fault:
                return False, self.fault
            if tick is not None and tick() is False:
                self.abort()
                return False, "aborted by the user"
            time.sleep(0.01)
        q, _ = self.joint_state()
        err = float(np.max(np.abs(q - np.asarray(q_target)))) if q is not None else np.inf
        if err > tol:
            return True, f"reached with {err:.4f} rad residual"
        return True, "ok"
