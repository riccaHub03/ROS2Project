"""Focused window for the sim-to-real mirror demo.

One 3D view shows the PyBullet twin (translucent blue) over the real iiwa (solid grey). One headline shows the mirror
state. The side panel holds the twin-robot gap and the three demo steps: 1 align, 2 arm, 3 move the twin.

    ros2 run medrob_lab_demos mirror_view --start-twin   # also starts the headless PyBullet twin (ROS domain 87)
    ros2 run medrob_lab_demos mirror_view                # the twin already runs (headless or in the workbench)

sim_to_real_mirror runs as usual in its own terminal. This window calls its /mirror/align, /mirror/arm and /mirror/hold
services (keys A, Space and H, as in the mirror's terminal) and sends the demo goals to the twin, always relative to the
pose where the mirror was armed. It never publishes anything to the robot.

The right-hand tabs (control_panel.py) add joint jogs, Cartesian jogs of the TCP, programs loaded from JSON files
(programs/, e.g. a straight back-and-forth line) and a page of node information; every motion is a twin goal that is
planned with the twin's own kinematics first and refused if a joint would leave the mirror's box.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import pkgutil
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import pybullet as pb
import pybullet_data
import rclpy
from PyQt5.QtCore import QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import (QApplication, QFrame, QHBoxLayout, QLabel, QMainWindow, QPushButton, QSizePolicy,
                             QVBoxLayout, QWidget)
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .mirror_core import JOINT_NAMES
from .sim_to_real_mirror import COMMANDING_ACTIVE, LBRState, _pick

TEACHING_DIR = Path(__file__).resolve().parents[4]
DEFAULT_TWIN_PROJECT = TEACHING_DIR / "twin" / "iiwa7_twin_project.json"
DEFAULT_TWIN_WS = TEACHING_DIR / "lbr_pybullet_ros"
PRESETS = (("A1 +10°", 0.17), ("A1 +34°", 0.60), ("Back", 0.0))   # A1 offsets (rad) from the armed pose
FRI_STATES = {0: "IDLE", 1: "MONITORING_WAIT", 2: "MONITORING_READY", 3: "COMMANDING_WAIT", 4: "COMMANDING_ACTIVE"}
FRESH_S = 0.5          # joint states older than this count as missing
MIRROR_FRESH_S = 1.5   # /mirror/status comes at 5 Hz
ALIGN_TOL = 0.05       # rad, the mirror's default align_tol
LIMIT_HOLD_S = 0.6     # show "at box limit" this long after the mirror last clamped a goal
SYNC_HIDE, SYNC_SHOW = math.radians(0.3), math.radians(0.6)   # twin drawn only when it differs from the robot

FOV = 40.0             # deg, vertical field of view of the 3D view
BACKGROUND = (11, 20, 33)
FLOOR_RGBA = [0.075, 0.13, 0.22, 1.0]
GRID_RGBA = [0.14, 0.23, 0.36, 1.0]
ROBOT_RGBA = [0.80, 0.84, 0.89, 1.0]   # the real robot: solid light grey, like the arm in the room
TWIN_RGBA = [0.10, 0.60, 1.00, 0.55]   # the twin: translucent blue, so the robot stays visible inside it
NEUTRAL = "#1f3049"
STATES = {   # state key -> (pill background, text and border colour)
    "off": ("#162236", "#8ea2bd"),
    "idle": ("#162236", "#dce7f5"),
    "busy": ("#3a2f12", "#f5b83d"),
    "ready": ("#13345c", "#8cc4ff"),
    "armed": ("#0f3b2b", "#3ddc97"),
    "limit": ("#3a2f12", "#f5b83d"),
    "hold": ("#3e2810", "#ff9f43"),
    "fault": ("#431b23", "#ff8a8a"),
}
DOT = {"ok": "#3ddc97", "warn": "#f5b83d", "off": "#5d7391"}
MESSAGE = {"info": "#c9d6e8", "ok": "#3ddc97", "warn": "#f5b83d", "error": "#ff8a8a"}

STYLE = """
QWidget#root { background: #0b1421; }
QLabel { color: #e3ebf6; }
QLabel:disabled { color: #4a5d78; }
QLabel#title { font-size: 22px; font-weight: bold; }
QLabel#subtitle { color: #8ea2bd; font-size: 14px; }
QLabel#pill { font-size: 18px; font-weight: bold; border-radius: 22px; padding: 9px 26px; }
QFrame#panel { background: #101b2c; border: 1px solid #1f3049; border-radius: 12px; }
QFrame#rule { background: #1f3049; border: none; min-height: 1px; max-height: 1px; }
QLabel#eyebrow { color: #8ea2bd; font-size: 13px; font-weight: bold; }
QLabel#big { font-size: 54px; font-weight: bold; color: #f2f6fb; }
QLabel#caption { color: #a9b9cf; font-size: 14px; }
QLabel#check { color: #c9d6e8; font-size: 14px; }
QLabel#badge { color: #4cc3ff; border: 2px solid #2f6f95; border-radius: 14px; font-size: 14px; font-weight: bold;
               min-width: 24px; max-width: 24px; min-height: 24px; max-height: 24px; }
QLabel#stepTitle { color: #dce7f5; font-size: 15px; font-weight: bold; }
QLabel#keycap { color: #9fb2cc; border: 1px solid #3a5478; border-radius: 5px; padding: 1px 7px; font-size: 12px; }
QLabel#message { font-size: 14px; }
QPushButton { background: #172a43; color: #dce7f5; border: 1px solid #2a4366; border-radius: 9px; padding: 10px 12px;
              font-size: 15px; min-height: 24px; }
QPushButton:hover { background: #1d3557; }
QPushButton:disabled { background: #0f1a2b; color: #4a5d78; border-color: #182840; }
QPushButton QLabel { font-size: 15px; background: transparent; }
QPushButton[role="primary"] { background: #2c6bd1; border-color: #4a8df0; }
QPushButton[role="primary"] QLabel { color: #ffffff; font-weight: bold; }
QPushButton[role="danger"] { background: #4a1f28; border-color: #c2475a; }
QPushButton[role="danger"] QLabel { color: #ffe1e1; font-weight: bold; }
"""


def _deg(rad: float) -> float:
    return math.degrees(rad)


class RosLink:
    """Both ROS worlds, each in its own context spun in a background thread; the window polls snapshot()."""

    def __init__(self, sim_domain: int, robot_domain: int):
        self.lock = threading.Lock()
        self.q_sim = self.q_robot = None
        self.t_sim = self.t_robot = self.t_status = self.t_fri = -1e9
        self.status: dict = {}
        self.fri = self.mode = None
        self.times_sim, self.times_robot = deque(maxlen=200), deque(maxlen=200)
        self.inbox: deque = deque()   # service replies and twin events for the window thread
        self.contexts = [Context(), Context()]
        rclpy.init(args=[], context=self.contexts[0], domain_id=sim_domain)
        rclpy.init(args=[], context=self.contexts[1], domain_id=robot_domain)
        sim = Node("mirror_view_sim", context=self.contexts[0])
        robot = Node("mirror_view", context=self.contexts[1])
        self.nodes = [sim, robot]
        sim.create_subscription(JointState, "/lbr/joint_states", self._on_sim, 10)
        sim.create_subscription(String, "/lbr_tutorial/status", self._on_twin_event, 10)
        self.pub_goal = sim.create_publisher(JointState, "/lbr_tutorial/joint_goal", 10)
        self.pub_pose = sim.create_publisher(PoseStamped, "/lbr_tutorial/pose_goal", 10)
        self.cancel_client = sim.create_client(Trigger, "/lbr_tutorial/cancel")
        robot.create_subscription(JointState, "/lbr/joint_states", self._on_robot, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        robot.create_subscription(String, "/mirror/status", self._on_status, latched)
        if LBRState is not None:
            robot.create_subscription(LBRState, "/lbr/state", self._on_fri, 10)
        self.clients = {"align": robot.create_client(Trigger, "/mirror/align"),
                        "arm": robot.create_client(SetBool, "/mirror/arm"),
                        "hold": robot.create_client(SetBool, "/mirror/hold")}
        self.executors, self.threads = [], []
        for node, ctx in zip(self.nodes, self.contexts):
            executor = SingleThreadedExecutor(context=ctx)
            executor.add_node(node)
            thread = threading.Thread(target=executor.spin, daemon=True)
            thread.start()
            self.executors.append(executor)
            self.threads.append(thread)

    def _on_sim(self, msg: JointState) -> None:
        q = _pick(msg)
        if q is not None:
            with self.lock:
                self.q_sim, self.t_sim = q, time.monotonic()
                self.times_sim.append(self.t_sim)

    def _on_robot(self, msg: JointState) -> None:
        q = _pick(msg)
        if q is not None:
            with self.lock:
                self.q_robot, self.t_robot = q, time.monotonic()
                self.times_robot.append(self.t_robot)

    def _on_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.status, self.t_status = data, time.monotonic()

    def _on_fri(self, msg) -> None:
        with self.lock:
            self.fri, self.mode, self.t_fri = int(msg.session_state), int(msg.operation_mode), time.monotonic()

    def _on_twin_event(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(data, dict):
            self.inbox.append(("twin", data))

    @property
    def twin_seen(self) -> bool:
        return self.t_sim > -1e9

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self.lock:
            return dict(q_sim=self.q_sim if now - self.t_sim < FRESH_S else None,
                        q_robot=self.q_robot if now - self.t_robot < FRESH_S else None,
                        status=dict(self.status) if now - self.t_status < MIRROR_FRESH_S else None,
                        fri=self.fri if now - self.t_fri < FRESH_S else None,
                        mode=self.mode if now - self.t_fri < FRESH_S else None,
                        rate_sim=self._rate(self.times_sim, now), rate_robot=self._rate(self.times_robot, now))

    @staticmethod
    def _rate(times, now, window=2.0) -> float:
        recent = [t for t in times if now - t < window]
        return (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 2 and recent[-1] > recent[0] else 0.0

    def call(self, name: str, value: bool | None = None) -> bool:
        """Call a mirror service without blocking; the reply arrives in the inbox. False if the mirror is absent."""
        client = self.clients[name]
        if not client.service_is_ready():
            return False
        request = Trigger.Request() if name == "align" else SetBool.Request(data=bool(value))

        def done(future):
            error = future.exception()
            self.inbox.append(("reply", name, value, None if error else future.result(), error))

        client.call_async(request).add_done_callback(done)
        return True

    def send_goal(self, q: np.ndarray) -> None:
        self.pub_goal.publish(JointState(name=list(JOINT_NAMES), position=[float(x) for x in q]))

    def send_pose(self, xyz, quat) -> None:
        """Straight TCP line of the twin to this pose (robot base frame, the twin's TCP)."""
        msg = PoseStamped()
        msg.header.frame_id = "lbr_link_0"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in xyz)
        (msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z,
         msg.pose.orientation.w) = (float(v) for v in quat)
        self.pub_pose.publish(msg)

    def cancel_twin(self) -> bool:
        if not self.cancel_client.service_is_ready():
            return False
        self.cancel_client.call_async(Trigger.Request())
        return True

    def graph(self) -> tuple[str, str]:
        """Node names seen in the twin domain and in the robot domain."""
        out = []
        for node in self.nodes:
            try:
                names = sorted(f"{ns.rstrip('/')}/{n}" for n, ns in node.get_node_names_and_namespaces())
            except Exception as exc:   # graph queries can fail while a context shuts down
                names = [f"({exc})"]
            out.append(", ".join(names))
        return out[0], out[1]

    def close(self) -> None:
        for executor in self.executors:
            executor.shutdown(timeout_sec=1.0)
        for thread in self.threads:
            thread.join(timeout=2.0)
        for node in self.nodes:
            node.destroy_node()
        for ctx in self.contexts:
            if ctx.ok():
                rclpy.shutdown(context=ctx)


class Scene:
    """Kinematic PyBullet scene rendered off-screen: the twin as a translucent ghost over the solid robot."""

    def __init__(self, urdf: str):
        self.client = pb.connect(pb.DIRECT)
        self.renderer = self._load_egl()   # before any body is loaded, or the EGL renderer does not draw it
        self._floor()
        self.robot = pb.loadURDF(urdf, useFixedBase=True, physicsClientId=self.client)
        self.twin = pb.loadURDF(urdf, useFixedBase=True, physicsClientId=self.client)
        self.joints = [i for i in range(pb.getNumJoints(self.robot, physicsClientId=self.client))
                       if pb.getJointInfo(self.robot, i, physicsClientId=self.client)[2] == pb.JOINT_REVOLUTE][:7]
        self._colour(self.robot, ROBOT_RGBA)
        self._colour(self.twin, TWIN_RGBA)
        self.shown = {self.robot: True, self.twin: True}
        self.twin_solid = False

    def _load_egl(self) -> int:
        """Window-less GPU rendering (about 10 ms per 1280x720 frame); the CPU renderer is the fallback."""
        try:
            egl = pkgutil.get_loader("eglRenderer")
            if egl is not None and pb.loadPlugin(egl.get_filename(), "_eglRendererPlugin",
                                                 physicsClientId=self.client) >= 0:
                return pb.ER_BULLET_HARDWARE_OPENGL
        except Exception as error:   # no EGL device or driver
            print(f"mirror_view: EGL renderer failed ({error}); using the slower CPU renderer", file=sys.stderr)
        return pb.ER_TINY_RENDERER

    def _floor(self) -> None:
        """A calm floor instead of PyBullet's checker board: a dark plate with thin grid lines every 0.5 m.

        Built from boxes, not a texture: with the EGL renderer, loadTexture ids do not reliably match its textures.
        """
        def box(half, xyz, rgba):
            shape = pb.createVisualShape(pb.GEOM_BOX, halfExtents=half, rgbaColor=rgba, physicsClientId=self.client)
            pb.createMultiBody(baseVisualShapeIndex=shape, basePosition=xyz, physicsClientId=self.client)

        box([8.0, 8.0, 0.005], [0, 0, -0.005], FLOOR_RGBA)
        for k in np.arange(-3.0, 3.01, 0.5):
            box([3.0, 0.004, 0.0005], [0, k, 0.0005], GRID_RGBA)
            box([0.004, 3.0, 0.0005], [k, 0, 0.0005], GRID_RGBA)

    def _colour(self, body: int, rgba: list) -> None:
        for shape in pb.getVisualShapeData(body, physicsClientId=self.client):
            pb.changeVisualShape(body, shape[1], rgbaColor=rgba, physicsClientId=self.client)

    def set_pose(self, body: int, q: np.ndarray | None) -> None:
        show = q is not None
        if show != self.shown[body]:   # hide a body without data by moving it below the floor
            pb.resetBasePositionAndOrientation(body, [0, 0, 0] if show else [0, 0, -50], [0, 0, 0, 1],
                                               physicsClientId=self.client)
            self.shown[body] = show
        if show:
            for joint, value in zip(self.joints, q):
                pb.resetJointState(body, joint, float(value), physicsClientId=self.client)

    def set_twin_solid(self, solid: bool) -> None:
        """Without robot data the twin is drawn almost opaque, so the view does not look empty."""
        if solid != self.twin_solid:
            self._colour(self.twin, TWIN_RGBA[:3] + [0.9 if solid else TWIN_RGBA[3]])
            self.twin_solid = solid

    def frame(self, sweep: float = 0.6) -> tuple[list, float] | None:
        """Camera target and distance that fit the drawn robots, including an A1 sweep of +/-sweep rad (the box demo)."""
        points = [np.zeros(3)]
        for body, shown in self.shown.items():
            if shown:
                points += [np.array(pb.getLinkState(body, link, physicsClientId=self.client)[4])
                           for link in range(pb.getNumJoints(body, physicsClientId=self.client))]
        if len(points) == 1:
            return None
        points = np.array(points)
        swept = [points]
        for angle in (-sweep, sweep):
            c, s = math.cos(angle), math.sin(angle)
            swept.append(points @ np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]))
        points = np.vstack(swept)
        low, high = points.min(axis=0), points.max(axis=0)
        radius = float(np.linalg.norm(high - low)) / 2 + 0.12   # + link thickness
        return list((low + high) / 2), max(0.9, 0.95 * radius / math.sin(math.radians(FOV / 2)))

    def render(self, width: int, height: int, camera: list) -> np.ndarray:
        yaw, pitch, distance, target = camera
        view = pb.computeViewMatrixFromYawPitchRoll(target, distance, yaw, pitch, 0, 2)
        projection = pb.computeProjectionMatrixFOV(FOV, width / height, 0.05, 30.0)
        _, _, rgba, _, seg = pb.getCameraImage(width, height, view, projection, renderer=self.renderer,
                                               physicsClientId=self.client)
        rgb = np.asarray(rgba, dtype=np.uint8).reshape(height, width, 4)[:, :, :3].copy()
        rgb[np.asarray(seg).reshape(height, width) < 0] = BACKGROUND
        return rgb

    def close(self) -> None:
        pb.disconnect(physicsClientId=self.client)


class View3D(QWidget):
    """The rendered scene with a two-item legend; drag to orbit, scroll to zoom, double-click to reset."""
    YAW, PITCH = 50.0, -45.0   # a steep three-quarter view: A1 rotations read as clear arcs

    def __init__(self):
        super().__init__()
        self.setMinimumSize(560, 400)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setCursor(Qt.OpenHandCursor)
        self.camera = [self.YAW, self.PITCH, 2.0, [0.2, 0.0, 0.4]]   # yaw, pitch (deg), distance (m), target
        self.goal = None            # (target, distance) the camera glides to
        self.frame_request = True   # fit the robots once their joint states arrive
        self.image = None
        self.dirty = True
        self.border = QColor(NEUTRAL)
        self.legend = (True, True, False)   # twin has data, robot has data, twin hidden on the robot
        self._drag = None
        self._hover = False

    def render_size(self) -> tuple[int, int]:
        w, h = max(self.width(), 64), max(self.height(), 64)
        scale = min(1.0, math.sqrt(1.5e6 / (w * h)))   # cap the render cost; larger windows are scaled up
        return int(w * scale) // 2 * 2, int(h * scale) // 2 * 2

    def set_frame(self, rgb: np.ndarray) -> None:
        h, w, _ = rgb.shape
        self.image = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888).copy()
        self.dirty = False
        self.update()

    def set_border(self, colour: str) -> None:
        if QColor(colour) != self.border:
            self.border = QColor(colour)
            self.update()

    def set_legend(self, twin_ok: bool, robot_ok: bool, on_robot: bool) -> None:
        if (twin_ok, robot_ok, on_robot) != self.legend:
            self.legend = (twin_ok, robot_ok, on_robot)
            self.update()

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        frame = QRectF(self.rect()).adjusted(1.5, 1.5, -1.5, -1.5)
        path = QPainterPath()
        path.addRoundedRect(frame, 12, 12)
        painter.fillPath(path, QColor(*BACKGROUND))
        if self.image is not None:
            painter.setClipPath(path)
            painter.drawImage(QRectF(self.rect()), self.image)
            painter.setClipping(False)
        self._paint_legend(painter)
        if self._hover:
            painter.setPen(QColor("#7f95b2"))
            painter.setFont(QFont("DejaVu Sans", 10))
            painter.drawText(QRectF(0, self.height() - 40, self.width() - 22, 24), Qt.AlignRight | Qt.AlignVCenter,
                             "drag: orbit · scroll: zoom · double-click: reset view")
        painter.setPen(QPen(self.border, 3))
        painter.setBrush(Qt.NoBrush)   # the legend left a brush set; drawPath would fill the whole view with it
        painter.drawPath(path)

    def _paint_legend(self, painter: QPainter) -> None:
        twin_ok, robot_ok, on_robot = self.legend
        twin = "Twin · same pose as the robot" if on_robot else "Twin · simulation" if twin_ok else "Twin · no data"
        items = [(QColor(40, 150, 255, 230), twin, twin_ok),
                 (QColor(204, 214, 227), "Real iiwa · measured" if robot_ok else "Real iiwa · no data", robot_ok)]
        painter.setFont(QFont("DejaVu Sans", 12))
        metrics = painter.fontMetrics()
        x, y, pad, swatch, gap = 22, self.height() - 58, 14, 16, 26
        width = pad * 2 + sum(swatch + 9 + metrics.horizontalAdvance(text) for _, text, _ in items) + gap
        box = QPainterPath()
        box.addRoundedRect(QRectF(x, y, width, 38), 10, 10)
        painter.fillPath(box, QColor(11, 20, 33, 210))
        cx = x + pad
        for colour, text, ok in items:
            if not ok:
                colour.setAlpha(70)
            painter.setPen(Qt.NoPen)
            painter.setBrush(colour)
            painter.drawRoundedRect(QRectF(cx, y + 11, swatch, swatch), 4, 4)
            painter.setPen(QColor("#dce7f5") if ok else QColor("#6a7d97"))
            painter.drawText(QRectF(cx + swatch + 9, y, 400, 38), Qt.AlignLeft | Qt.AlignVCenter, text)
            cx += swatch + 9 + metrics.horizontalAdvance(text) + gap

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self.dirty = True

    def enterEvent(self, event) -> None:
        self._hover = True
        self.update()

    def leaveEvent(self, event) -> None:
        self._hover = False
        self.update()

    def mousePressEvent(self, event) -> None:
        if event.button() == Qt.LeftButton:
            self._drag = event.pos()
            self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, event) -> None:
        if self._drag is not None:
            delta = event.pos() - self._drag
            self._drag = event.pos()
            self.camera[0] -= delta.x() * 0.4
            self.camera[1] = max(-89.0, min(-3.0, self.camera[1] - delta.y() * 0.3))
            self.goal = None   # manual control wins over automatic framing
            self.dirty = True

    def mouseReleaseEvent(self, event) -> None:
        self._drag = None
        self.setCursor(Qt.OpenHandCursor)

    def mouseDoubleClickEvent(self, event) -> None:
        self.camera[0], self.camera[1] = self.YAW, self.PITCH
        self.frame_request = True
        self.dirty = True

    def wheelEvent(self, event) -> None:
        self.camera[2] = max(0.6, min(5.0, self.camera[2] * (0.9 if event.angleDelta().y() > 0 else 1.1)))
        self.goal = None
        self.dirty = True

    def glide(self) -> None:
        """Move the camera a quarter of the way to its goal per frame (settles in about 0.4 s at 30 fps)."""
        if self.goal is None:
            return
        target, distance = np.array(self.goal[0]), self.goal[1]
        now_target, now_distance = np.array(self.camera[3]), self.camera[2]
        new_target = now_target + 0.25 * (target - now_target)
        new_distance = now_distance + 0.25 * (distance - now_distance)
        if np.max(np.abs(new_target - target)) < 2e-3 and abs(new_distance - distance) < 2e-3:
            new_target, new_distance, self.goal = target, distance, None
        self.camera[2], self.camera[3] = float(new_distance), [float(v) for v in new_target]
        self.dirty = True


class KeyButton(QPushButton):
    """A large push button with its keyboard shortcut drawn as a key cap on the right."""

    def __init__(self, text: str, key: str, slot):
        super().__init__()
        self.setFocusPolicy(Qt.NoFocus)   # Space must reach the window, not press a focused button
        self.setMinimumHeight(46)
        row = QHBoxLayout(self)
        row.setContentsMargins(14, 0, 12, 0)
        self.label = QLabel(text)
        cap = QLabel(key, objectName="keycap")
        cap.setAlignment(Qt.AlignCenter)
        cap.setFixedHeight(22)
        for label in (self.label, cap):
            label.setAttribute(Qt.WA_TransparentForMouseEvents)
        row.addWidget(self.label, 0, Qt.AlignVCenter)
        row.addStretch()
        row.addWidget(cap, 0, Qt.AlignVCenter)
        self.clicked.connect(slot)

    def set_text(self, text: str) -> None:
        if self.label.text() != text:
            self.label.setText(text)

    def set_role(self, role: str) -> None:
        if (self.property("role") or "") != role:
            self.setProperty("role", role)
            for widget in [self] + self.findChildren(QLabel):
                widget.style().unpolish(widget)
                widget.style().polish(widget)


class TwinProcess:
    """The headless PyBullet twin (lbr_pybullet_ros tutorial bringup with the twin project) in its own process group."""

    def __init__(self, project: Path, workspace: Path, domain: int):
        log_dir = Path.home() / ".ros" / "log"
        log_dir.mkdir(parents=True, exist_ok=True)
        self.log_path = log_dir / f"mirror_view_twin_{time.strftime('%Y%m%d_%H%M%S')}.log"
        self._log = open(self.log_path, "w")
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain), LBR_PYBULLET_PROJECT=str(project))
        self.proc = subprocess.Popen(["bash", "-c", 'cd "$1" && exec ./scripts/run_demo.sh bringup', "twin",
                                      str(workspace)], env=env, stdout=self._log, stderr=subprocess.STDOUT,
                                     start_new_session=True)

    def stop(self) -> None:
        for sig, wait in ((signal.SIGINT, 6.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
            if self.proc.poll() is not None:
                break
            try:
                os.killpg(self.proc.pid, sig)
                self.proc.wait(wait)
            except ProcessLookupError:
                break
            except subprocess.TimeoutExpired:
                continue
        self._log.close()


class MirrorWindow(QMainWindow):
    def __init__(self, link: RosLink, scene: Scene, sim_domain: int, robot_domain: int, box: float = 0.35):
        super().__init__()
        self.link, self.scene, self.box = link, scene, box
        self.twin: TwinProcess | None = None
        self.armed = self.aligning = False
        self.q0 = None          # robot pose when the mirror was armed: the presets are relative to it
        self.fault = None       # why the mirror disarmed itself, until the next align or arm
        self.clamped = 0
        self.limit_at = -1e9
        self.twin_on_robot = False
        self._scene_key = None
        self._presence = (False, False)
        self._ticks = 0
        self.setWindowTitle("Sim → Real Mirror")
        self.setStyleSheet(STYLE)
        self._build(sim_domain, robot_domain)
        self.say("Waiting for the twin, the robot and the mirror.", "info")
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(33)   # the 3D view is redrawn at up to 30 fps, only when something changed

    # ------------------------------------------------------------------ layout
    def _build(self, sim_domain: int, robot_domain: int) -> None:
        root = QWidget(objectName="root")
        outer = QVBoxLayout(root)
        outer.setContentsMargins(22, 16, 22, 20)
        outer.setSpacing(14)
        header = QHBoxLayout()
        titles = QVBoxLayout()
        titles.setSpacing(3)
        titles.addWidget(QLabel("Sim → Real mirror", objectName="title"))
        titles.addWidget(QLabel(f"The PyBullet twin (ROS domain {sim_domain}) drives the real iiwa 7 "
                                f"(domain {robot_domain})", objectName="subtitle"))
        header.addLayout(titles)
        header.addStretch()
        self.pill = QLabel(objectName="pill")
        self.pill.setAlignment(Qt.AlignCenter)
        self.pill.setMinimumWidth(310)
        header.addWidget(self.pill)
        outer.addLayout(header)
        body = QHBoxLayout()
        body.setSpacing(16)
        self.view = View3D()
        body.addWidget(self.view, 1)
        body.addWidget(self._panel())
        self.body = body
        self.controls = None
        outer.addLayout(body, 1)
        self.setCentralWidget(root)

    @staticmethod
    def _rule() -> QFrame:
        return QFrame(objectName="rule")

    def _panel(self) -> QFrame:
        panel = QFrame(objectName="panel")
        panel.setFixedWidth(384)
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(22, 18, 22, 18)
        lay.setSpacing(8)
        lay.addWidget(QLabel("TWIN – ROBOT GAP", objectName="eyebrow"))
        self.gap = QLabel("—", objectName="big")
        lay.addWidget(self.gap)
        self.gap_caption = QLabel(objectName="caption")
        self.gap_caption.setWordWrap(True)
        self.gap_caption.setMinimumHeight(40)
        lay.addWidget(self.gap_caption)
        lay.addSpacing(4)
        lay.addWidget(self._rule())
        lay.addSpacing(4)
        self.checks = {}
        for key in ("twin", "robot", "fri"):
            self.checks[key] = QLabel(objectName="check")
            self.checks[key].setTextFormat(Qt.RichText)
            lay.addWidget(self.checks[key])
        lay.addSpacing(4)
        lay.addWidget(self._rule())
        lay.addSpacing(8)
        self.align_button = KeyButton("Align twin to robot", "A", self.align)
        lay.addLayout(self._step("1", self.align_button))
        self.arm_button = KeyButton("Arm", "Space", self.toggle_arm)
        lay.addLayout(self._step("2", self.arm_button))
        self.hold_button = KeyButton("Hold", "H", self.toggle_hold)
        lay.addLayout(self._step("", self.hold_button))
        lay.addSpacing(6)
        title = QLabel("Move the twin", objectName="stepTitle")
        lay.addLayout(self._step("3", title))
        presets = QHBoxLayout()
        presets.setSpacing(8)
        presets.addSpacing(36)
        self.preset_buttons = []
        for text, offset in PRESETS:
            button = QPushButton(text)
            button.setFocusPolicy(Qt.NoFocus)
            button.setMinimumHeight(46)
            button.clicked.connect(lambda _=False, t=text, o=offset: self.preset(t, o))
            presets.addWidget(button)
            self.preset_buttons.append(button)
        lay.addLayout(presets)
        box = QLabel(f"Box: the robot stays within ±{_deg(self.box):.0f}° of the pose where it was armed.",
                     objectName="caption")
        box.setWordWrap(True)
        box.setContentsMargins(36, 2, 0, 0)
        lay.addWidget(box)
        lay.addStretch()
        self.message = QLabel(objectName="message")
        self.message.setWordWrap(True)
        self.message.setMinimumHeight(44)
        lay.addWidget(self.message)
        return panel

    @staticmethod
    def _step(number: str, widget: QWidget) -> QHBoxLayout:
        row = QHBoxLayout()
        row.setSpacing(10)
        badge = QLabel(number, objectName="badge" if number else "")
        badge.setAlignment(Qt.AlignCenter)
        badge.setFixedWidth(28)
        row.addWidget(badge)
        row.addWidget(widget, 1)
        return row

    # ------------------------------------------------------------------ actions
    def say(self, text: str, level: str = "info") -> None:
        self.message.setText(text)
        self.message.setStyleSheet(f"color: {MESSAGE[level]};")

    def align(self) -> None:
        if self.armed:
            self.say("Disarm before aligning.", "warn")
        elif self.link.call("align"):
            self.fault = None
            self.say("Aligning: the twin moves to the robot's pose. The robot does not move.", "info")
        else:
            self.say("The mirror is not running: start sim_to_real_mirror first.", "warn")

    def toggle_arm(self) -> None:
        if not self.link.call("arm", not self.armed):
            self.say("The mirror is not running: start sim_to_real_mirror first.", "warn")

    def toggle_hold(self) -> None:
        if not self.armed:
            return
        hold = bool((self.link.snapshot()["status"] or {}).get("hold"))
        self.link.call("hold", not hold)

    def preset(self, text: str, offset: float) -> None:
        if not self.armed or self.q0 is None:
            self.say("Arm first: the twin goals are relative to the armed pose.", "warn")
            return
        goal = self.q0.copy()
        goal[0] += offset
        self.link.send_goal(goal)
        beyond = (f" That is beyond the ±{_deg(self.box):.0f}° box: the robot stops at the box."
                  if abs(offset) > self.box else "")
        self.say(f"Twin goal: {text} from the armed pose.{beyond}", "info")

    def keyPressEvent(self, event) -> None:
        if event.isAutoRepeat():
            return
        actions = {Qt.Key_A: self.align, Qt.Key_Space: self.toggle_arm, Qt.Key_H: self.toggle_hold}
        if event.key() in actions:
            actions[event.key()]()
        else:
            super().keyPressEvent(event)

    # ------------------------------------------------------------------ updates
    def _tick(self) -> None:
        self._ticks += 1
        snap = self.link.snapshot()
        while self.link.inbox:
            self._handle(self.link.inbox.popleft())
        self._track(snap)
        if self.controls is not None:
            self.controls.tick(snap)
        self._draw(snap)
        if self._ticks % 3 == 0:
            self._refresh(snap)
            if self.controls is not None:
                self.controls.refresh(snap)

    def _handle(self, item: tuple) -> None:
        if item[0] == "reply":
            _, name, value, result, error = item
            if error is not None or result is None:
                self.say(f"/mirror/{name} failed: {error}", "error")
            elif not result.success:
                self.say(f"Refused: {result.message}", "warn")
            elif name == "hold":
                self.say("Hold: the robot slows down and ignores the twin." if value
                         else "Resumed: the robot follows the twin again.", "info")
        if item[0] == "twin" and self.controls is not None:
            self.controls.on_twin_event(item[1])
        if item[0] == "twin" and item[1].get("event") in ("rejected", "failed"):
            reason = item[1].get("reason") or item[1].get("message") or "busy"
            self.say(f"The twin {item[1]['event']} the goal: {reason}", "warn")

    def _track(self, snap: dict) -> None:
        """Edges of the mirror state: armed pose, disarm reason, end of alignment, box clamping."""
        status = snap["status"]
        armed = bool(status and status.get("armed"))
        if armed and not self.armed:
            q = snap["q_robot"] if snap["q_robot"] is not None else snap["q_sim"]
            self.q0 = None if q is None else q.copy()
            self.fault = None
            self.clamped = int(status.get("clamped", 0))
            self.say("Armed: the robot now follows the twin.", "ok")
        elif self.armed and not armed:
            reason = status.get("last_reason", "") if status else "the mirror stopped"
            self.q0 = None
            if reason in ("operator", "shutdown"):
                self.say("Disarmed: the robot holds its last command.", "info")
            else:
                self.fault = reason
                self.say(f"Stopped: {reason}.", "error")
        self.armed = armed
        aligning = bool(status and status.get("aligning"))
        if self.aligning and not aligning and not armed and status is not None:
            self.say("Aligned: the twin matches the robot. Press Space to arm.", "ok")
            self.view.frame_request = True
        self.aligning = aligning
        if armed:
            clamped = int(status.get("clamped", 0))
            if clamped > self.clamped:
                self.limit_at = time.monotonic()
            self.clamped = clamped

    def _draw(self, snap: dict) -> None:
        gap, _ = self._gap(snap)
        if gap is None or (self.twin_on_robot and gap > SYNC_SHOW):
            self.twin_on_robot = False
        elif gap < SYNC_HIDE:
            self.twin_on_robot = True   # coincident surfaces would flicker; one robot is drawn instead
        q_sim = None if self.twin_on_robot else snap["q_sim"]
        q_robot = snap["q_robot"]
        presence = (snap["q_sim"] is not None, q_robot is not None)
        if presence != self._presence:   # a robot appeared or vanished: fit the view again
            self._presence = presence
            self.view.frame_request = True
        key = (None if q_sim is None else np.round(q_sim, 4).tobytes(),
               None if q_robot is None else np.round(q_robot, 4).tobytes())
        if key != self._scene_key:
            self._scene_key = key
            self.scene.set_pose(self.scene.robot, q_robot)
            self.scene.set_pose(self.scene.twin, q_sim)
            self.scene.set_twin_solid(q_robot is None)
            self.view.dirty = True
        if self.view.frame_request:
            framing = self.scene.frame()
            if framing is not None:
                self.view.goal, self.view.frame_request = framing, False
        self.view.glide()
        if self.view.dirty:
            width, height = self.view.render_size()
            self.view.set_frame(self.scene.render(width, height, self.view.camera))

    @staticmethod
    def _gap(snap: dict) -> tuple[float | None, int | None]:
        if snap["q_sim"] is None or snap["q_robot"] is None:
            return None, None
        diff = np.abs(snap["q_sim"] - snap["q_robot"])
        joint = int(np.argmax(diff))
        return float(diff[joint]), joint

    @staticmethod
    def _fri(snap: dict):
        return snap["fri"] if snap["fri"] is not None else (snap["status"] or {}).get("fri_session_state")

    def _ready(self, snap: dict, gap: float | None) -> bool:
        status = snap["status"] or {}
        fri = self._fri(snap)
        return bool(status.get("robot_state_fresh") and status.get("sim_state_fresh") and gap is not None
                    and gap < ALIGN_TOL and not status.get("aligning") and fri in (None, COMMANDING_ACTIVE))

    def _state(self, snap: dict, gap: float | None) -> tuple[str, str]:
        status = snap["status"]
        if status is None:
            return "MIRROR NOT RUNNING", "off"
        if status.get("armed"):
            if status.get("hold"):
                return "ARMED · HOLD", "hold"
            if time.monotonic() - self.limit_at < LIMIT_HOLD_S:
                return "ARMED · AT BOX LIMIT", "limit"
            return "ARMED · FOLLOWING", "armed"
        if status.get("aligning"):
            return "ALIGNING", "busy"
        if self.fault:
            return "STOPPED", "fault"
        if self._ready(snap, gap):
            return "READY TO ARM", "ready"
        return "NOT ARMED", "idle"

    def _refresh(self, snap: dict) -> None:
        status, q_sim, q_robot = snap["status"], snap["q_sim"], snap["q_robot"]
        gap, joint = self._gap(snap)
        text, key = self._state(snap, gap)
        background, colour = STATES[key]
        self.pill.setText(text)
        self.pill.setStyleSheet(f"background: {background}; color: {colour}; border: 1px solid {colour};")
        self.view.set_border(colour if key in ("busy", "armed", "limit", "hold", "fault") else NEUTRAL)
        self.view.set_legend(q_sim is not None, q_robot is not None, self.twin_on_robot)

        self.gap.setText("—" if gap is None else f"{_deg(gap):.1f}°")
        self.gap.setStyleSheet("color: #4a5d78;" if gap is None else "")
        if gap is None:
            caption = "Needs joint states from both the twin and the robot."
        elif self.armed and self.q0 is not None:
            moved = int(np.argmax(np.abs(q_sim - self.q0)))
            caption = (f"A{moved + 1} since arming:  twin {_deg(q_sim[moved] - self.q0[moved]):+.1f}°   "
                       f"robot {_deg(q_robot[moved] - self.q0[moved]):+.1f}°")
        else:
            caption = f"Largest joint difference: A{joint + 1}"
        self.gap_caption.setText(caption)

        fri = self._fri(snap)
        rows = {"twin": ("ok", "Twin · joint states live") if q_sim is not None
                else ("off", "Twin · no data: start the twin"),
                "robot": ("ok", "Robot · joint states live") if q_robot is not None
                else ("off", "Robot · no data yet (driver, LBRServer, enabling)")}
        if fri == COMMANDING_ACTIVE:
            rows["fri"] = ("ok", "FRI · COMMANDING_ACTIVE")
        elif fri in (2, 3):
            rows["fri"] = ("warn", f"FRI · {FRI_STATES[fri]}: hold the enabling switch and Start")
        elif fri is None and q_robot is not None:
            rows["fri"] = ("off", "FRI · no /lbr/state (mock hardware)")
        elif fri is None:   # lbr-stack publishes nothing until the robot reaches COMMANDING_WAIT
            rows["fri"] = ("warn", "FRI · start LBRServer, hold enabling + Start")
        else:
            rows["fri"] = ("warn", f"FRI · {FRI_STATES.get(fri, fri)}")
        for name, (level, line) in rows.items():
            self.checks[name].setText(f'<span style="color:{DOT[level]}">●</span>&nbsp;&nbsp;{line}')

        alive = status is not None
        robot_ok = bool(alive and status.get("robot_state_fresh"))
        sim_ok = bool(alive and status.get("sim_state_fresh"))
        ready = self._ready(snap, gap)
        self.align_button.setEnabled(alive and robot_ok and not self.armed and not self.aligning)
        self.align_button.set_role("primary" if self.align_button.isEnabled() and not ready else "")
        if self.armed:
            self.arm_button.set_text("Disarm")
            self.arm_button.setEnabled(True)
            self.arm_button.set_role("danger")
        else:
            self.arm_button.set_text("Arm")
            self.arm_button.setEnabled(alive and robot_ok and sim_ok and not self.aligning)
            self.arm_button.set_role("primary" if ready else "")
        hold = bool(alive and status.get("hold"))
        self.hold_button.set_text("Resume" if hold else "Hold")
        self.hold_button.setEnabled(self.armed)
        for button in self.preset_buttons:
            button.setEnabled(self.armed and self.q0 is not None and not hold)

    def attach_controls(self, planner, error: str | None) -> None:
        """Add the joint / Cartesian / program / info tabs (control_panel.py) to the right of the panel."""
        from .control_panel import ControlPanel
        self.controls = ControlPanel(self, self.link, planner, error)
        self.body.addWidget(self.controls)

    def start_twin(self, project: Path, workspace: Path, domain: int) -> None:
        """Start the headless twin, unless one already publishes joint states in this domain."""
        if self.link.twin_seen:
            self.say(f"A twin is already running in domain {domain}; using it.", "info")
            return
        self.twin = TwinProcess(project, workspace, domain)
        print(f"mirror_view: started the PyBullet twin in domain {domain}; log {self.twin.log_path}", flush=True)
        self.say("Starting the PyBullet twin …", "info")

    def closeEvent(self, event) -> None:
        self.timer.stop()
        if self.twin is not None:
            self.twin.stop()
        self.link.close()
        self.scene.close()
        event.accept()


def _robot_urdf(project: Path) -> str:
    try:
        urdf = json.loads(project.read_text()).get("robot_urdf", "")
        if urdf and Path(urdf).is_file():
            return urdf
    except (OSError, json.JSONDecodeError):
        pass
    print(f"mirror_view: no robot URDF in {project}; drawing PyBullet's built-in iiwa", file=sys.stderr)
    return os.path.join(pybullet_data.getDataPath(), "kuka_iiwa", "model.urdf")


def main(argv=None) -> None:
    argv = sys.argv if argv is None else argv
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sim-domain", type=int, default=int(os.environ.get("MIRROR_SIM_DOMAIN", 87)))
    parser.add_argument("--robot-domain", type=int, default=int(os.environ.get("MIRROR_ROBOT_DOMAIN", 30)))
    parser.add_argument("--start-twin", action="store_true",
                        help="also start the headless PyBullet twin in the sim domain (skipped if one is running)")
    parser.add_argument("--twin-project", type=Path,
                        default=Path(os.environ.get("MIRROR_TWIN_PROJECT", DEFAULT_TWIN_PROJECT)))
    parser.add_argument("--twin-workspace", type=Path, default=Path(os.environ.get("LBR_PYBULLET_WS", DEFAULT_TWIN_WS)))
    parser.add_argument("--box", type=float, default=0.35, help="the mirror's box parameter (rad), for the labels")
    parser.add_argument("--size", default="2060x1180", help="window size, e.g. 1920x1080")
    parser.add_argument("--no-controls", action="store_true", help="the original window without the control tabs")
    parser.add_argument("--snapshot", type=Path, default=None, help="(tests) save a picture of the window and quit")
    parser.add_argument("--snapshot-after", type=float, default=12.0)
    parser.add_argument("--snapshot-tab", type=int, default=0)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv)[1:])
    if args.sim_domain == args.robot_domain:
        sys.exit("sim and robot must use different ROS domains")
    width, height = (int(v) for v in args.size.lower().split("x"))

    app = QApplication([argv[0]])
    app.setApplicationName("Sim → Real Mirror")
    app.setFont(QFont("DejaVu Sans", 10))
    app.setStyle("Fusion")
    link = RosLink(args.sim_domain, args.robot_domain)
    scene = Scene(_robot_urdf(args.twin_project))
    window = MirrorWindow(link, scene, args.sim_domain, args.robot_domain, args.box)
    window.sim_domain, window.robot_domain = args.sim_domain, args.robot_domain
    if not args.no_controls:
        planner, error = None, None
        try:
            from .twin_control import TwinPlanner, load_twin_kinematics
            planner = TwinPlanner(*load_twin_kinematics(args.twin_project, args.twin_workspace), args.box)
        except Exception as exc:   # the joint tab and the info tab still work without the twin's kinematics
            error = f"twin kinematics not available ({exc})"
            print(f"mirror_view: {error}", file=sys.stderr)
        window.attach_controls(planner, error)
        if args.snapshot is not None:
            window.controls.tabs.setCurrentIndex(args.snapshot_tab)
    window.resize(width, height)
    window.show()
    if args.start_twin:   # listen first: never start a second twin in the same domain
        QTimer.singleShot(2500, lambda: window.start_twin(args.twin_project, args.twin_workspace, args.sim_domain))
    signal.signal(signal.SIGINT, lambda *_: window.close())   # Ctrl-C in the terminal closes the window cleanly
    if args.snapshot is not None:
        QTimer.singleShot(int(args.snapshot_after * 1000), lambda: (window.grab().save(str(args.snapshot)), window.close()))
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
