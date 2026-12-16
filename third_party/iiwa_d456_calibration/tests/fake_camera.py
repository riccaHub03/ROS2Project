#!/usr/bin/env python3
"""Fake D456 for the mock rehearsal: renders the board on the (mock) robot's flange from /lbr/joint_states with a
known camera pose and board mount (truth.json), and publishes what realsense2_camera would: colour image + info,
aligned depth + info, /tf_static camera_link -> camera_color_optical_frame.
  python3 tests/fake_camera.py TRUTH_JSON"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calib import se3  # noqa: E402
from calib.board import BoardSpec  # noqa: E402
from calib.kin import Chain  # noqa: E402
from calib.render import PAPER_M, SynthCamera  # noqa: E402
from tests.synthetic_handeye import perturbed_chain  # noqa: E402

JOINTS = [f"lbr_A{i}" for i in range(1, 8)]


class FakeCamera(Node):
    def __init__(self, truth):
        super().__init__("fake_d456")
        self.spec = BoardSpec(**truth["board"])
        self.cam = SynthCamera(self.spec)
        self.X = np.array(truth["X"])            # T_cam_base
        self.Y = np.array(truth["Y"])            # T_flange_board
        self.depth_bias_m = truth.get("depth_bias_m", 0.0)
        self.chain = perturbed_chain(Chain.load(), np.random.default_rng(truth.get("kin_seed", 5)),
                                     truth.get("kin_mm", 0.3), truth.get("kin_deg", 0.02))
        self.rng = np.random.default_rng(1)
        self.q = None
        self.static_q = np.array(truth["q0"]) if truth.get("static") else None   # camera-only tests: no robot
        self.create_subscription(JointState, "/lbr/joint_states", self.on_js, 10)
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_img = self.create_publisher(Image, "/camera/camera/color/image_raw", qos)
        self.pub_info = self.create_publisher(CameraInfo, "/camera/camera/color/camera_info", 5)
        self.pub_dep = self.create_publisher(Image, "/camera/camera/aligned_depth_to_color/image_raw", qos)
        self.pub_dinfo = self.create_publisher(CameraInfo, "/camera/camera/aligned_depth_to_color/camera_info", 5)
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_tf = self.create_publisher(TFMessage, "/tf_static", latched)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = "camera_link", "camera_color_optical_frame"
        T_cl = np.array(truth["T_camera_link_color_optical"])
        q = se3.R_to_quat_xyzw(T_cl[:3, :3])
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = T_cl[:3, 3].tolist()
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q.tolist()
        t.header.stamp = self.get_clock().now().to_msg()
        self.pub_tf.publish(TFMessage(transforms=[t]))
        self.create_timer(0.1, self.tick)
        self.frames = 0

    def on_js(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in JOINTS):
            self.q = np.array([msg.position[idx[n]] for n in JOINTS])

    def info(self, stamp):
        m = CameraInfo()
        m.header.stamp, m.header.frame_id = stamp, "camera_color_optical_frame"
        m.width, m.height = self.cam.size
        m.distortion_model = "plumb_bob"
        m.d = self.cam.D.tolist()
        m.k = self.cam.K.ravel().tolist()
        m.r = np.eye(3).ravel().tolist()
        P = np.zeros((3, 4))
        P[:3, :3] = self.cam.K
        m.p = P.ravel().tolist()
        return m

    def depth_image(self, T):
        w, h = self.cam.size
        depth = np.full((h, w), 1600, np.uint16)
        pw, ph = PAPER_M.get(self.spec.paper, self.spec.size_m)
        bw, bh = self.spec.size_m
        if (bw < bh) != (pw < ph):
            pw, ph = ph, pw
        c = self.spec.centre_m
        corners = np.array([[c[0] - pw / 2, c[1] - ph / 2, 0], [c[0] + pw / 2, c[1] - ph / 2, 0],
                            [c[0] + pw / 2, c[1] + ph / 2, 0], [c[0] - pw / 2, c[1] + ph / 2, 0]])
        P = (T[:3, :3] @ corners.T + T[:3, 3:4]).T
        if np.any(P[:, 2] < 0.1):
            return depth
        uv = (self.cam.K @ (P / P[:, 2:3]).T).T[:, :2]
        mask = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(mask, np.round(uv).astype(np.int32), 1)
        v, u = np.nonzero(mask)
        n, p0 = T[:3, 2], T[:3, 3]
        rays = np.linalg.inv(self.cam.K) @ np.vstack([u, v, np.ones_like(u)])
        tz = (n @ p0) / (n @ rays)                    # z of the plane along each ray (rays have z = 1)
        z = tz + self.depth_bias_m + self.rng.normal(0, 0.002, tz.shape)
        depth[v, u] = np.clip(z * 1000, 0, 65535).astype(np.uint16)
        return depth

    def tick(self):
        if self.q is None and self.static_q is None:
            return
        if self.q is None:
            self.q = self.static_q
        T = self.X @ self.chain.fk(self.q) @ self.Y
        img = self.cam.render(T, rng=self.rng)
        stamp = self.get_clock().now().to_msg()
        m = Image()
        m.header.stamp, m.header.frame_id = stamp, "camera_color_optical_frame"
        m.height, m.width = img.shape[:2]
        m.encoding, m.step = "rgb8", img.shape[1] * 3
        m.data = img.tobytes()
        self.pub_img.publish(m)
        self.pub_info.publish(self.info(stamp))
        d = self.depth_image(T)
        md = Image()
        md.header = m.header
        md.height, md.width = d.shape
        md.encoding, md.step = "16UC1", d.shape[1] * 2
        md.data = d.tobytes()
        self.pub_dep.publish(md)
        self.pub_dinfo.publish(self.info(stamp))
        self.frames += 1


def main():
    truth = json.loads(Path(sys.argv[1]).read_text())
    rclpy.init()
    node = FakeCamera(truth)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
