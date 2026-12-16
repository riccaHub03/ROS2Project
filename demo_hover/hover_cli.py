#!/usr/bin/env python3
"""Type "抓取剪刀" / "grasp scissors": the iiwa 7 (no gripper) moves its flange above that instrument, pointing down.

One command, one look: the instrument is segmented once by SAM3 in the live D456 image, located on the table in the
camera frame, put in the robot base frame with the hand-eye calibration, and only then is the motion planned. Nothing
is re-measured during the motion.

    python3 demo_hover/hover_cli.py                 # camera, SAM3 and the robot driver in ROS domain 0
    python3 demo_hover/hover_cli.py --aut           # robot in AUT: every motion asks for y and counts down 3 s
    python3 demo_hover/hover_cli.py --dry-run       # detect and plan only, never move

Needs: the D456 + SAM3 running (ros2 launch medrob_lab_demos d456_sam3.launch.py), the lbr-stack driver with
lbr_joint_position_command_controller active and LBRServer in COMMANDING_ACTIVE, the mirror NOT armed, and the
hand-eye calibration config/handeye_current.json.

    python3 demo_hover/hover_cli.py --chat --aut    # free dialogue through a local LLM (hover_llm.py)

Commands at the prompt (with --chat: say anything instead; these still work after a '!'):
    抓取<器械> [n] | grasp <instrument> [n]   detect, plan, ask, move above it (n picks the n-th largest instance)
    up        back to the approach pose above the current instrument
    home      move to the home pose (--home-q), out of the camera's view of the table
    back      return to the pose the robot had before the first motion
    q         quit (the robot holds where it is)

Where the flange goes: above the instrument's centre on the table, flange z axis vertical down, flange x axis along
the instrument's main axis. Height of the flange above the table = --tool-length (what is mounted on the flange,
measured along its axis) + --clearance. It comes down the last --approach metres vertically.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
import threading
import time
import urllib.request
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from std_msgs.msg import Float32, String

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calib import se3  # noqa: E402
from calib.kin import Chain  # noqa: E402
from calib.plan import move_duration  # noqa: E402
from calib.rosio import COMMANDING_ACTIVE, RobotLink, image_to_numpy  # noqa: E402
from calib.safety import check_mode, confirm, hold_hint, is_aut, mode_name  # noqa: E402
from hover_llm import LLM_URL, Agent  # noqa: E402  (same folder: the dialogue front end, --chat)

# ----------------------------------------------------------------------------------------------- command parsing
# Chinese and English names -> SAM3 prompt (specific English names segment best).
NAMES = {
    "剪刀": "scissors", "手术剪": "scissors", "组织剪": "scissors", "scissors": "scissors",
    "镊子": "tweezers", "tweezers": "tweezers", "forceps": "forceps",
    "手术刀": "scalpel", "刀片": "scalpel", "刀": "scalpel", "scalpel": "scalpel",
    "持针器": "needle holder", "持针钳": "needle holder", "needle holder": "needle holder",
    "止血钳": "hemostat", "血管钳": "hemostat", "hemostat": "hemostat", "clamp": "clamp",
    "钳子": "forceps", "钳": "forceps",
    # SAM3 knows the class far better than the names (2026-11-24, cell_02 crop): "surgical instrument" 0.86-0.90 on
    # all four, "tweezers" 0.10, "scalpel" 0.03, "hemostat" 0.00; ring-handled ones answer to "forceps" 0.97.
    "器械": "surgical instrument", "手术器械": "surgical instrument", "instrument": "surgical instrument",
    # other things on the table (any other English name is passed to SAM3 as typed)
    "托盘": "tray", "黑盒子": "black box", "黑色盒子": "black box", "黑盒": "black box", "盒子": "box", "盒": "box", "弯盘": "kidney dish", "注射器": "syringe", "纱布": "gauze",
    "棋盘格": "checkerboard", "标定板": "checkerboard", "杯子": "cup", "瓶子": "bottle", "笔": "pen",
}
FILLER = ["pick up", "hover", "above", "over", "move", "go", "to", "please", "grasp", "grab", "pick", "take", "get",
          "the", "a", "an",
          "悬停", "上方", "上面", "移到", "移动", "抓取", "抓起", "抓住", "夹取", "拿起", "请", "一下", "那个", "这个",
          "把", "抓", "拿", "夹", "去", "到", "在", "的"]


def _llm_prompt(text: str, timeout: float = 8.0) -> str | None:
    """Ask the local OpenAI-compatible server (vLLM, scripts/llm_server.sh of the students) for an English prompt."""
    try:
        with urllib.request.urlopen(LLM_URL + "/models", timeout=0.5) as r:
            model = json.loads(r.read())["data"][0]["id"]
        body = json.dumps({"model": model, "temperature": 0, "max_tokens": 12, "messages": [
            {"role": "system", "content": "You translate a robot command into the English name of the surgical "
                                          "instrument it refers to, for an image segmentation model. Reply with "
                                          "the instrument name only (1-3 lowercase words), or 'none'."},
            {"role": "user", "content": text}]}).encode()
        req = urllib.request.Request(LLM_URL + "/chat/completions", body, {"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            out = json.loads(r.read())["choices"][0]["message"]["content"].strip().lower().strip(".'\"")
    except Exception:  # server down, timeout, unexpected reply
        return None
    return out if re.fullmatch(r"[a-z][a-z \-]{1,30}", out) and out != "none" else None


def parse_command(line: str, use_llm: bool = True):
    """'抓取剪刀 2' -> ('scissors', 2, 'dictionary'). (None, n, why) if no instrument was recognised."""
    text = line.strip().lower()
    n = 1
    ms = list(re.finditer(r"(?:#|第)?\s*(\d+)\s*(?:个|号|件)?", text))    # 器械 3 上方 / scissors 2 / 第2个
    if ms:
        m = ms[-1]
        n, text = max(1, int(m.group(1))), (text[:m.start()] + " " + text[m.end():]).strip()
    for key in sorted(NAMES, key=len, reverse=True):   # longest name first: 持针器 before 钳
        if key in text:
            return NAMES[key], n, "dictionary"
    rest = text
    for f in sorted(FILLER, key=len, reverse=True):
        rest = re.sub(rf"\b{re.escape(f)}\b" if f.isascii() else re.escape(f), " ", rest)
    rest = " ".join(rest.split())
    if rest and rest.isascii() and re.fullmatch(r"[a-z][a-z \-]{1,30}", rest):
        return rest, n, "as typed"
    if rest and use_llm:
        out = _llm_prompt(line)
        if out:
            return out, n, "local LLM"
    return None, n, f"no instrument name recognised in '{line.strip()}'"


# ----------------------------------------------------------------------------------------------- ROS plumbing
class DomainNode:
    """One node in its own context (ROS domain), spun in a background thread."""

    def __init__(self, name: str, domain: int):
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=domain)
        self.node = Node(name, context=self.ctx)
        self.exec = MultiThreadedExecutor(num_threads=3, context=self.ctx)
        self.exec.add_node(self.node)
        self.thread = threading.Thread(target=self.exec.spin, daemon=True)
        self.thread.start()

    def close(self):
        try:
            self.exec.shutdown(timeout_sec=1.0)
            self.thread.join(timeout=2.0)
            self.node.destroy_node()
        finally:
            if self.ctx.ok():
                rclpy.shutdown(context=self.ctx)


def _stamp_ns(header) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


class Perception:
    """Camera frames + SAM3 masks (sam3_ros): send a prompt, collect the masks computed for it."""

    def __init__(self, node: Node, ns: str = "/camera/camera"):
        self.node, self.lock = node, threading.Lock()
        self.colors, self.depths, self.masks = deque(maxlen=60), deque(maxlen=60), deque(maxlen=20)
        # SAM3 on the CPU takes ~10 s per mask: by then its frame has left the 4 s buffers above. These keep one
        # frame every 0.5 s for 40 s; the scene is static while we look (the robot does not move during detection).
        self.colors_sparse, self.depths_sparse = deque(maxlen=80), deque(maxlen=80)
        self.last_color_stamp = 0
        self.K = self.D = None
        self.active, self.score = "", float("nan")
        sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Image, f"{ns}/color/image_raw",
                                 lambda m: self._put(self.colors, m, self.colors_sparse), sensor)
        node.create_subscription(Image, f"{ns}/aligned_depth_to_color/image_raw",
                                 lambda m: self._put(self.depths, m, self.depths_sparse), sensor)
        node.create_subscription(CameraInfo, f"{ns}/color/camera_info", self._on_info, sensor)
        node.create_subscription(Image, "/sam3/mask", lambda m: self._put(self.masks, m), 5)
        node.create_subscription(Float32, "/sam3/score", lambda m: setattr(self, "score", float(m.data)), 5)
        node.create_subscription(String, "/sam3/active_prompt", lambda m: setattr(self, "active", m.data), latched)
        self.pub_prompt = node.create_publisher(String, "/sam3/prompt", 10)
        self.param_cli = node.create_client(SetParameters, "/image_throttle/set_parameters")
        self.roi = None

    def set_roi(self, roi) -> bool:
        """Crop of the colour image that image_throttle forwards to SAM3 ([x, y, w, h] pixels; None = whole)."""
        if not self.param_cli.wait_for_service(timeout_sec=2.0):
            return False
        value = [int(v) for v in roi] if roi is not None else [0, 0, 0, 0]
        fut = self.param_cli.call_async(SetParameters.Request(
            parameters=[Parameter("roi", Parameter.Type.INTEGER_ARRAY, value).to_parameter_msg()]))
        end = time.monotonic() + 3.0
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        ok = fut.done() and fut.result() is not None and all(r.successful for r in fut.result().results)
        if ok:
            self.roi = tuple(value) if roi is not None else None
        return ok

    def color_size(self):
        with self.lock:
            return (self.colors[-1][1].width, self.colors[-1][1].height) if self.colors else None

    def _put(self, buf, msg, sparse=None):
        item = (_stamp_ns(msg.header), msg, time.monotonic())
        with self.lock:
            buf.append(item)
            if sparse is not None and (not sparse or item[0] - sparse[-1][0] >= 500_000_000):
                sparse.append(item)
            if buf is self.colors:
                self.last_color_stamp = item[0]

    def _pair(self, dense, sparse, stamp):
        """Frame with the mask's stamp: within 80 ms in the dense buffer, else within 300 ms in the sparse one."""
        with self.lock:
            best = min(dense, key=lambda x: abs(x[0] - stamp), default=None)
            if best is not None and abs(best[0] - stamp) <= 80e6:
                return best, abs(best[0] - stamp) / 1e6
            best = min(sparse, key=lambda x: abs(x[0] - stamp), default=None)
        if best is not None and abs(best[0] - stamp) <= 300e6:
            return best, abs(best[0] - stamp) / 1e6
        return None, None

    def _on_info(self, msg):
        self.K = np.array(msg.k, float).reshape(3, 3)
        self.D = np.array(msg.d, float) if len(msg.d) else np.zeros(5)

    def ready(self) -> str | None:
        """None if camera, depth and SAM3 are all live, else what is missing."""
        now = time.monotonic()
        with self.lock:
            c = self.colors[-1][2] if self.colors else -1e9
            d = self.depths[-1][2] if self.depths else -1e9
        if now - c > 2.0:
            return "no colour images on /camera/camera/color/image_raw"
        if now - d > 2.0:
            return "no aligned depth on /camera/camera/aligned_depth_to_color/image_raw"
        if self.K is None:
            return "no camera_info"
        if not self.active:
            return "sam3_mask_node not seen (/sam3/active_prompt)"
        return None

    def detect(self, prompt: str, n_masks: int = 3, timeout: float = 20.0):
        """Send the prompt; return (bgr, depth_m, mask) of the latest of n_masks masks computed for it, or a reason."""
        t_sent = time.monotonic()
        while time.monotonic() - t_sent < timeout:
            if self.active != prompt:
                self.pub_prompt.publish(String(data=prompt))     # the node's prompt topic is volatile: resend
                time.sleep(0.3)
                continue
            if not hasattr(self, "_t_active") or self._t_active[0] != prompt:
                # a mask counts only if SAM3 computed it on a frame taken after the prompt became active (an
                # inference that started with the previous prompt can finish after the switch)
                self._t_active = (prompt, self.last_color_stamp)
            want = "" if self.roi is None else "#roi=" + ",".join(str(v) for v in self.roi)
            with self.lock:
                fresh = [m for m in self.masks if m[0] > self._t_active[1]
                         and ("#roi=" + m[1].header.frame_id.split("#roi=")[1] if "#roi=" in m[1].header.frame_id
                              else "") == want]
            if len(fresh) >= n_masks:
                break
            time.sleep(0.05)
        else:
            return None, f"SAM3 gave no mask for '{prompt}' within {timeout:.0f} s"
        stamp, mmsg, _ = fresh[-1]
        col, dt_c = self._pair(self.colors, self.colors_sparse, stamp)
        dep, dt_d = self._pair(self.depths, self.depths_sparse, stamp)
        if col is None:
            return None, "no colour frame with the mask's time stamp"
        if dep is None:
            return None, "no depth frame with the mask's time stamp"
        bgr = image_to_numpy(col[1])                 # calib.rosio returns RGB for rgb8 and bgr8
        if bgr.ndim == 3:
            bgr = cv2.cvtColor(bgr, cv2.COLOR_RGB2BGR)
        depth = image_to_numpy(dep[1]).astype(np.float32)
        depth = depth * 0.001 if dep[1].encoding in ("16UC1", "mono16") else depth
        mask = image_to_numpy(mmsg) > 127
        if mask.ndim == 3:
            mask = mask[..., 0]
        if "#roi=" in mmsg.header.frame_id:       # computed on a crop: put it back into the whole image
            x, y, w, h = (int(v) for v in mmsg.header.frame_id.split("#roi=")[1].split(","))
            full = np.zeros(bgr.shape[:2], bool)
            crop = cv2.resize(mask.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
            full[y:y + h, x:x + w] = crop[: full.shape[0] - y, : full.shape[1] - x]
            mask = full
        if mask.shape != bgr.shape[:2]:
            mask = cv2.resize(mask.astype(np.uint8), (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_NEAREST) > 0
        return (bgr, depth, mask, self.score, max(dt_c, dt_d)), None


# ----------------------------------------------------------------------------------------------- geometry
def rays(K, D, us, vs):
    """Pixels -> unit-depth rays (x, y, 1) in the optical frame, lens distortion removed."""
    pts = np.column_stack([us, vs]).astype(np.float64).reshape(-1, 1, 2)
    xn = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
    return np.column_stack([xn, np.ones(len(xn))])


def fit_plane(P, iters: int = 3, keep: float = 0.8):
    """Least-squares plane with trimming: -> (unit normal towards the camera, point, rms m)."""
    for _ in range(iters):
        c = P.mean(axis=0)
        n = np.linalg.svd(P - c, full_matrices=False)[2][2]
        r = np.abs((P - c) @ n)
        P = P[r <= np.quantile(r, keep)] if len(P) > 200 else P
    c = P.mean(axis=0)
    n = np.linalg.svd(P - c, full_matrices=False)[2][2]
    if n @ c > 0:          # normal towards the camera (the camera is at the origin)
        n = -n
    return n, c, float(np.sqrt(np.mean(((P - c) @ n) ** 2)))


def instances(mask, depth, K, D, min_area: int = 150, ring_px: int = 40):
    """Split the mask; for each instance find the table plane around it (depth in a ring outside the mask) and put
    the mask pixels on that plane. Thin, shiny instruments have little depth of their own; the cloth around them
    has plenty. -> list of dicts, largest first (all in the camera optical frame, metres)."""
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    H, W = mask.shape
    out = []
    for i in sorted(range(1, count), key=lambda i: -stats[i, cv2.CC_STAT_AREA]):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        x, y, w, h = (int(stats[i, k]) for k in (cv2.CC_STAT_LEFT, cv2.CC_STAT_TOP, cv2.CC_STAT_WIDTH,
                                                    cv2.CC_STAT_HEIGHT))
        x0, y0, x1, y1 = max(0, x - ring_px), max(0, y - ring_px), min(W, x + w + ring_px), min(H, y + h + ring_px)
        inst_mask = labels == i
        ring = np.zeros_like(mask)
        ring[y0:y1, x0:x1] = True
        ring &= ~cv2.dilate(mask.astype(np.uint8), np.ones((9, 9), np.uint8)).astype(bool)   # off every instance
        rv, ru = np.nonzero(ring)
        z = depth[rv, ru]
        ok = np.isfinite(z) & (z > 0.15) & (z < 3.0)
        d = dict(area_px=area, bbox=[x, y, w, h], plane_pts=int(ok.sum()))
        vs, us = np.nonzero(inst_mask)
        d["centroid_px"] = [float(us.mean()), float(vs.mean())]
        if ok.sum() >= 300:
            sel = np.flatnonzero(ok)[:: max(1, ok.sum() // 5000)]
            P = rays(K, D, ru[sel], rv[sel]) * z[sel, None]
            n, c, rms = fit_plane(P)
            R = rays(K, D, us[:: max(1, len(us) // 4000)], vs[:: max(1, len(us) // 4000)])
            t = (n @ c) / (R @ n)                      # ray-plane intersection
            pts = R * t[:, None]
            centre = np.median(pts, axis=0)
            axis = np.linalg.svd(pts - centre, full_matrices=False)[2][0]
            proj = (pts - centre) @ axis
            d.update(method="mask on table plane", plane_n=n.tolist(), plane_c=c.tolist(), plane_rms_mm=rms * 1000,
                     p_cam=centre.tolist(), axis_cam=axis.tolist(),
                     length_m=float(np.percentile(proj, 97) - np.percentile(proj, 3)))
        else:
            d.update(method=None, why=f"too little depth around the instrument ({int(ok.sum())} px)")
        out.append(d)
    return out


def R_down(axis_xy) -> np.ndarray:
    """Flange orientation: z straight down, x along the given horizontal direction."""
    x = np.array([axis_xy[0], axis_xy[1], 0.0])
    x /= np.linalg.norm(x)
    z = np.array([0.0, 0.0, -1.0])
    return np.column_stack([x, np.cross(z, x), z])


# ----------------------------------------------------------------------------------------------- planning
class Planner:
    def __init__(self, chain: Chain, a, board_pts=None):
        self.chain, self.a = chain, a
        self.margin = math.radians(a.min_margin_deg)
        self.board_pts = board_pts        # outline of the calibration plate in the flange frame (4 x 3), or None

    def margin_deg(self, q) -> float:
        return float(np.degrees(np.min(np.minimum(q - self.chain.lower, self.chain.upper - q))))

    def ik(self, T, q_now):
        """Best IK solution: seeds = current pose + 'arm over the target, flange down' poses. -> q or None."""
        th1 = math.atan2(T[1, 3], T[0, 3])
        seeds = [np.asarray(q_now, float)]
        for a2, a4, a6 in ((30, -90, 60), (45, -80, 55), (20, -100, 60), (40, -60, 80)):
            seeds.append(np.radians([math.degrees(th1), a2, 0, a4, 0, a6, 0]))      # elbow up, flange down
            t1 = math.degrees(th1) + (180 if th1 < 0 else -180)                     # same, base turned half way
            seeds.append(np.radians([t1, -a2, 0, -a4, 0, -a6, 0]))
        best = None
        for s in seeds:
            q, ok, pe, re_ = self.chain.ik(T, s, q_rest=s, margin_rad=self.margin, iters=400)
            if not ok:
                continue
            cost = float(np.sum(np.abs(q - q_now))) - 0.5 * self.margin_deg(q) / 57.3
            if best is None or cost < best[0]:
                best = (cost, q)
        return None if best is None else best[1]

    def check_segment(self, qa, qb, ctx, label, line=None):
        """Sample the joint-space move; -> (ok, report dict)."""
        a = self.a
        worst = dict(min_link_z=1e9, min_tool_z=1e9, min_board_z=1e9, min_margin=1e9, min_cam_dist=1e9,
                     max_line_dev=0.0)
        for s in np.linspace(0, 1, 41):
            q = qa + s * (qb - qa)
            L = self.chain.links(q)
            zs = [L[n][2, 3] for n in ("lbr_link_3", "lbr_link_4", "lbr_link_5", "lbr_link_6", "lbr_link_7")]
            T = L["lbr_link_ee"]
            worst["min_link_z"] = min(worst["min_link_z"], min(zs) - ctx["table_z"])
            worst["min_tool_z"] = min(worst["min_tool_z"], T[2, 3] - a.tool_length - ctx["table_z"])
            if self.board_pts is not None:      # the plate reaches ~20 cm sideways: a tilted flange dips a corner
                zb = (T[:3, :3] @ self.board_pts.T)[2] + T[2, 3]
                worst["min_board_z"] = min(worst["min_board_z"], float(zb.min()) - ctx["table_z"])
            worst["min_margin"] = min(worst["min_margin"], self.margin_deg(q))
            if ctx.get("cam_pos") is not None:
                d = min(np.linalg.norm(L[n][:3, 3] - ctx["cam_pos"])
                        for n in ("lbr_link_4", "lbr_link_5", "lbr_link_6", "lbr_link_7", "lbr_link_ee"))
                worst["min_cam_dist"] = min(worst["min_cam_dist"], d)
            if line is not None:
                p0, p1 = line
                u = (p1 - p0) / max(np.linalg.norm(p1 - p0), 1e-9)
                v = T[:3, 3] - p0
                worst["max_line_dev"] = max(worst["max_line_dev"], float(np.linalg.norm(v - (v @ u) * u)))
        why = []
        if worst["min_link_z"] < a.link_clearance:
            why.append(f"an arm link comes within {worst['min_link_z'] * 100:.0f} cm of the table")
        need = a.clearance - 0.005 if label == "descend" else min(a.clearance, 0.05)
        if worst["min_tool_z"] < need:
            why.append(f"the tool comes within {worst['min_tool_z'] * 100:.0f} cm of the table")
        if worst["min_board_z"] < a.board_clearance:
            why.append(f"a corner of the calibration plate comes within {worst['min_board_z'] * 100:.0f} cm of the table")
        if worst["min_margin"] < a.min_margin_deg - 0.5:
            why.append(f"a joint comes within {worst['min_margin']:.0f}° of its limit")
        if worst["min_cam_dist"] < a.camera_clearance:
            why.append(f"the arm comes within {worst['min_cam_dist'] * 100:.0f} cm of the camera")
        if float(np.degrees(np.max(np.abs(qb - qa)))) > a.max_joint_move_deg:
            why.append(f"a joint would turn {np.degrees(np.max(np.abs(qb - qa))):.0f}° in one move (the arm would "
                       "swing over to its other configuration)")
        if worst["max_line_dev"] > 0.005:
            why.append(f"the vertical approach deviates {worst['max_line_dev'] * 1000:.0f} mm from the line")
        T = move_duration(self.chain, qa, qb, vmax_joint=a.vmax_joint,
                          vmax_point=a.vmax_approach if label == "descend" else a.vmax_point)
        rep = dict(label=label, duration_s=round(T, 1), max_joint_deg=round(float(np.degrees(np.max(np.abs(qb - qa)))), 1),
                   **{k: round(v, 3) for k, v in worst.items() if v != 1e9})
        return not why, rep, why

    def plan(self, q_now, target, ctx, current_pre=None):
        """target: dict(p (hover point of the flange), axis). -> (segments [(label, qa, qb, T)], reports, why)."""
        a = self.a
        p_hover, axis = np.asarray(target["p"], float), np.asarray(target["axis"], float)
        p_pre = p_hover + np.array([0, 0, a.approach])
        r = float(np.hypot(*p_hover[:2]))
        if not a.reach_min <= r <= a.reach_max:
            return None, [], [f"the instrument is {r:.2f} m from the robot's base axis (allowed {a.reach_min:.2f}–"
                              f"{a.reach_max:.2f} m)"]
        best = None
        for sgn in (1.0, -1.0):          # flange x along +axis or -axis: same hover, different A7
            R = R_down(sgn * axis[:2])
            q_pre = self.ik(se3.make_T(R, p_pre), q_now)
            if q_pre is None:
                continue
            q_hov = self.ik(se3.make_T(R, p_hover), q_pre)
            if q_hov is None:
                continue
            cost = float(np.sum(np.abs(q_pre - q_now)))
            if best is None or cost < best[0]:
                best = (cost, q_pre, q_hov)
        if best is None:
            return None, [], ["no inverse-kinematics solution with the flange pointing down there (keeping "
                              f"{a.min_margin_deg:.0f}° from every joint limit)"
                              + (f"; it is {r:.2f} m from the base axis and the elbow cannot fold that far: "
                                 "put it at least 0.46 m away" if r < 0.46 else "")]
        _, q_pre, q_hov = best
        segs, reps, why = [], [], []
        q = np.asarray(q_now, float)
        if current_pre is not None:
            ok, rep, w = self.check_segment(q, current_pre, ctx, "lift")
            segs.append(("lift", q, current_pre, rep["duration_s"])); reps.append(rep); why += w
            q = current_pre
        ok, rep, w = self.check_segment(q, q_pre, ctx, "transfer")
        segs.append(("transfer", q, q_pre, rep["duration_s"])); reps.append(rep); why += w
        ok, rep, w = self.check_segment(q_pre, q_hov, ctx, "descend", line=(p_pre, p_hover))
        segs.append(("descend", q_pre, q_hov, rep["duration_s"])); reps.append(rep); why += w
        return segs, reps, why


# ----------------------------------------------------------------------------------------------- main
def overlay(bgr, mask, insts, chosen, path, reach=None):
    """reach = (K, D, T_base_camera, table_z, r_min, r_max): draw the two circles on the table between which the
    flange can hover pointing down."""
    img = bgr.copy()
    if reach is not None:
        K, D, T_bc, table_z, r_min, r_max = reach
        T_cb = np.linalg.inv(T_bc)
        for r in (r_min, r_max):
            ang = np.linspace(-np.pi, np.pi, 181)
            P = np.column_stack([r * np.cos(ang), r * np.sin(ang), np.full_like(ang, table_z)])
            Pc = P @ T_cb[:3, :3].T + T_cb[:3, 3]
            # only what is near the field of view: the distortion model folds far-off points back into the image
            front = (Pc[:, 2] > 0.1) & (np.abs(Pc[:, 0]) < 1.3 * Pc[:, 2]) & (np.abs(Pc[:, 1]) < 0.9 * Pc[:, 2])
            if not front.any():
                continue
            px = cv2.projectPoints(Pc[front].reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2)
            idx = np.flatnonzero(front)
            for a, b, pa, pb in zip(idx[:-1], idx[1:], px[:-1], px[1:]):
                if b == a + 1 and max(abs(pa).max(), abs(pb).max()) < 5000:
                    cv2.line(img, tuple(int(v) for v in pa), tuple(int(v) for v in pb), (0, 255, 255), 2, cv2.LINE_AA)
    tint = np.array((53, 75, 230), np.float32)
    img[mask] = (0.55 * img[mask] + 0.45 * tint).astype(np.uint8)
    for k, d in enumerate(insts):
        x, y, w, h = d["bbox"]
        c = (0, 220, 0) if k == chosen else (255, 255, 255)
        cv2.rectangle(img, (x, y), (x + w, y + h), c, 2 if k == chosen else 1)
        cv2.putText(img, str(k + 1), (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
    cv2.imwrite(str(path), img)


def controllers(node: Node, timeout: float = 3.0) -> dict | None:
    from controller_manager_msgs.srv import ListControllers
    if not hasattr(controllers, "cli"):
        controllers.cli = node.create_client(ListControllers, "/lbr/controller_manager/list_controllers")
    if not controllers.cli.wait_for_service(timeout_sec=timeout):
        return None
    fut = controllers.cli.call_async(ListControllers.Request())
    end = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.02)
    return {c.name: c.state for c in fut.result().controller} if fut.done() and fut.result() else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calib", default=str(ROOT / "config" / "handeye_current.json"))
    ap.add_argument("--robot-domain", type=int, default=0,
                    help="ROS domain of the lbr-stack driver (0 = the calibration's own driver; the mirror's is 30)")
    ap.add_argument("--camera-domain", type=int, default=0)
    ap.add_argument("--tool-length", type=float, default=0.02,
                    help="how far whatever is mounted on the flange reaches beyond the flange face along its axis, m "
                         "(the calibration plate: tab + screw head, about 1 cm)")
    ap.add_argument("--clearance", type=float, default=0.15, help="tool tip above the table at the hover pose, m")
    ap.add_argument("--board-clearance", type=float, default=0.05,
                    help="every corner of the calibration plate stays this far above the table, m")
    ap.add_argument("--no-board", action="store_true", help="the calibration plate has been taken off the flange")
    ap.add_argument("--approach", type=float, default=0.06, help="vertical approach from above, m")
    ap.add_argument("--min-margin-deg", type=float, default=10.0, help="distance kept from every joint limit")
    ap.add_argument("--link-clearance", type=float, default=0.12, help="arm links (A3-A7) above the table, m")
    ap.add_argument("--camera-clearance", type=float, default=0.22,
                    help="link origins (A4 to the flange) kept this far from the camera, m. On the cell of "
                         "2026-12-03 the elbow is already 0.30 m from the overhead camera at the hand-eye start pose")
    ap.add_argument("--max-table-tilt-deg", type=float, default=8.0,
                    help="refuse when the table is not level in the robot frame (wrong hand-eye calibration)")
    ap.add_argument("--reach-min", type=float, default=0.46,
                    help="closest target to the base axis, m (nearer, the elbow A4 would pass its limit margin with "
                         "the flange pointing down at hover height)")
    ap.add_argument("--reach-max", type=float, default=0.72,
                    help="farthest target from the base axis, m (beyond, only the turned-over arm reaches it)")
    ap.add_argument("--max-joint-move-deg", type=float, default=100.0,
                    help="refuse a move in which any joint turns more than this")
    ap.add_argument("--vmax-joint", type=float, default=0.15, help="rad/s")
    ap.add_argument("--vmax-point", type=float, default=0.08, help="m/s of the wrist and flange")
    ap.add_argument("--vmax-approach", type=float, default=0.04, help="m/s for the vertical approach")
    ap.add_argument("--aut", action="store_true", help="allow motion in AUT (y + 3 s countdown every time)")
    ap.add_argument("--yes", action="store_true", help="T1 / mock: do not ask before moving (ignored in AUT)")
    ap.add_argument("--dry-run", action="store_true", help="detect and plan, never move")
    ap.add_argument("--assume-q", type=float, nargs=7, metavar="DEG",
                    help="dry run without a robot driver: plan from this joint pose (degrees) when there are no "
                         "joint states")
    ap.add_argument("--no-llm", action="store_true", help="dictionary only, never ask the local LLM")
    ap.add_argument("--chat", action="store_true",
                    help="free dialogue: a local LLM (bash demo_hover/llm_server.sh) reads what you say, writes the "
                         "SAM3 prompts, chooses among what SAM3 finds and asks for the motions (hover_llm.py)")
    ap.add_argument("--home-q", type=float, nargs=7, metavar="DEG",
                    default=[56.09, 46.12, -5.49, -72.55, 6.17, 59.50, 90.17],
                    help="home pose in degrees, out of the camera's view of the table ('home'; default: where the "
                         "robot stood during the recordings of 2026-12-03)")
    ap.add_argument("--table-z", type=float, default=-0.03,
                    help="table height in lbr_link_0, m, for the checks of 'home' before the first look")
    ap.add_argument("--masks", type=int, default=3, help="use the n-th SAM3 mask computed for the prompt")
    ap.add_argument("--detect-timeout", type=float, default=20.0, help="s (SAM3 on the CPU needs about 120)")
    ap.add_argument("--startup-timeout", type=float, default=60.0, help="s to wait for camera, SAM3 and robot")
    ap.add_argument("--roi", type=int, nargs=4, metavar=("X", "Y", "W", "H"),
                    help="only this part of the colour image goes to SAM3 (pixels); saved to --roi-file")
    ap.add_argument("--roi-file", default=str(ROOT / "config" / "hover_roi.json"))
    ap.add_argument("--pick-roi", action="store_true", help="draw the workspace on the current image, save, go on")
    ap.add_argument("--out", default=str(ROOT / "results" / f"hover_{time.strftime('%Y%m%d')}"))
    a = ap.parse_args()

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    log_path = out / f"session_{time.strftime('%H%M%S')}.jsonl"

    def log(rec):
        rec["t"] = time.strftime("%H:%M:%S")
        with log_path.open("a") as f:
            f.write(json.dumps(rec, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x)) + "\n")

    if not Path(a.calib).exists():
        sys.exit(f"no hand-eye calibration at {a.calib}: run the hand-eye steps first (handeye_collect, "
                 "handeye_solve --install). Without it the camera's points cannot be put in the robot's frame.")
    if a.chat:
        try:
            urllib.request.urlopen(LLM_URL + "/models", timeout=2.0).read()
        except OSError:
            sys.exit(f"--chat: no LLM server on {LLM_URL}. Start it first: bash demo_hover/llm_server.sh "
                     "(before the camera + SAM3 window, it needs the GPU memory while it loads)")
    cal = json.loads(Path(a.calib).read_text())
    T_bc = np.array(cal["T_base_color_optical"]["matrix"], float)
    cam_pos = T_bc[:3, 3]
    print(f"hand-eye: {a.calib}; camera at {np.round(cam_pos, 3).tolist()} m in lbr_link_0")
    chain = Chain.load()
    board_pts = None
    if not a.no_board and "T_flange_board" in cal and cal.get("board"):
        b = cal["board"]
        w, h, m = b["squares_x"] * b["square_m"], b["squares_y"] * b["square_m"], 0.02   # + 2 cm plate border
        Y = np.array(cal["T_flange_board"]["matrix"], float)
        corners = np.array([[-m, -m, 0, 1], [w + m, -m, 0, 1], [w + m, h + m, 0, 1], [-m, h + m, 0, 1]], float)
        board_pts = (Y @ corners.T).T[:, :3]
        r = np.linalg.norm(board_pts[:, :2], axis=1).max()
        print(f"calibration plate on the flange (from the hand-eye solution): reaches {r * 100:.0f} cm from the "
              "flange axis; its corners are checked against the table (--no-board once it is off)")
    elif not a.no_board:
        print("note: the hand-eye file has no plate geometry; if the plate is still on the flange, keep the flange "
              "level-ish and use a generous --clearance")
    planner = Planner(chain, a, board_pts)

    cam = DomainNode("hover_cli_camera", a.camera_domain)
    rob = cam if a.robot_domain == a.camera_domain else DomainNode("hover_cli_robot", a.robot_domain)
    per = Perception(cam.node)
    robot = RobotLink(rob, rate_hz=100.0)
    mirror = {"armed": None}
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rob.node.create_subscription(String, "/mirror/status",
                                 lambda m: mirror.update(armed=bool(json.loads(m.data).get("armed"))), latched)
    print(f"waiting for camera + SAM3 (domain {a.camera_domain}) and joint states (domain {a.robot_domain}) ...")
    end = time.monotonic() + a.startup_timeout
    no_robot_ok = a.dry_run and a.assume_q is not None
    while time.monotonic() < end and (per.ready() or not (robot.fresh() or no_robot_ok)):
        time.sleep(0.2)
    if per.ready():
        sys.exit(f"camera / SAM3 not ready: {per.ready()}. Start: ros2 launch medrob_lab_demos d456_sam3.launch.py")
    offline_q = None
    if not robot.fresh():
        time.sleep(3.0 if no_robot_ok else 0.0)       # the driver may just be slower than the camera
        if not robot.fresh() and no_robot_ok:
            offline_q = np.radians(a.assume_q)
            print(f"no /lbr/joint_states in domain {a.robot_domain}: DRY RUN plans from the assumed pose "
                  f"{[round(v, 1) for v in a.assume_q]}°")
        elif not robot.fresh():
            sys.exit(f"no /lbr/joint_states in domain {a.robot_domain}: is the lbr-stack driver running there and "
                     "LBRServer started on the smartPAD?")
    # Workspace crop for SAM3: instruments are a few pixels wide in the whole image.
    W, H = per.color_size()
    roi = None
    if a.pick_roi:
        with per.lock:
            msg = per.colors[-1][1]
        img = cv2.cvtColor(image_to_numpy(msg), cv2.COLOR_RGB2BGR)
        r = cv2.selectROI("hover_cli: drag a box around the instruments' area, Enter", img, showCrosshair=False)
        cv2.destroyAllWindows()
        if r[2] > 0 and r[3] > 0:
            roi = [int(v) for v in r]
    elif a.roi:
        roi = list(a.roi)
    if roi is not None:
        Path(a.roi_file).write_text(json.dumps({"roi": roi, "image_size": [W, H]}))
        print(f"workspace crop {roi} ({W}x{H}) saved to {a.roi_file}")
    elif Path(a.roi_file).exists():
        j = json.loads(Path(a.roi_file).read_text())
        sx, sy = W / j["image_size"][0], H / j["image_size"][1]
        roi = [round(j["roi"][0] * sx), round(j["roi"][1] * sy), round(j["roi"][2] * sx), round(j["roi"][3] * sy)]
        print(f"workspace crop {roi} from {a.roi_file}")
    else:
        print("no workspace crop (--pick-roi to draw one): SAM3 sees the whole image and may miss small instruments")
    t_state = time.monotonic() + 3.0      # /lbr/state comes at its own rate: without it AUT would read 'unknown'
    while offline_q is None and not robot.has_fri_state() and time.monotonic() < t_state:
        time.sleep(0.1)
    # exits in AUT without --aut (a dry run never moves, so it may look and plan in any mode)
    mode = check_mode(robot, a.aut or a.dry_run) if offline_q is None else "no robot"
    print(f"ready. {'DRY RUN: nothing will move. ' if a.dry_run else ''}"
          + ("" if a.chat else "Type e.g. 抓取剪刀 / grasp scalpel / 抓取镊子 2 / up / back / home / q.   ")
          + f"log: {log_path}")

    state = dict(q_start=None, pre=None, target=None, table_z=None, looks={})
    home_q = np.radians(a.home_q)

    def q_current():
        return offline_q if offline_q is not None else robot.joint_state()[0]

    def ensure_motion_allowed() -> str | None:
        if mirror["armed"]:
            return "the mirror is ARMED: disarm it (Space in the mirror window) first"
        c = controllers(rob.node)
        if c is None:
            return "controller_manager not reachable"
        if c.get("lbr_joint_position_command_controller") != "active":
            return ("lbr_joint_position_command_controller is not active "
                    f"({ {k: v for k, v in c.items() if 'broadcaster' not in k} }); in the Cartesian window press "
                    "'Back to joint position' first")
        if robot.has_fri_state() and robot.session != COMMANDING_ACTIVE:
            return "FRI is not COMMANDING_ACTIVE (start LBRServer)"
        if not robot.fresh():
            return "joint states stale"
        if mode_name(robot) != mode:
            return f"operating mode changed from {mode} to {mode_name(robot)}: restart this program"
        return None

    def execute(segs) -> tuple[bool, str]:
        """Ask, then move through the segments. -> (moved to the end, why not)."""
        why = ensure_motion_allowed()
        if why:
            print("  refused:", why)
            return False, "refused: " + why
        q_meas, _ = robot.joint_state()
        if np.max(np.abs(q_meas - segs[0][1])) > math.radians(0.5):
            print("  refused: the robot moved since the plan was made; plan again")
            return False, "refused: the robot moved since the plan was made"
        total = sum(s[3] for s in segs)
        if not confirm(mode, a.yes, f"  move ({total:.0f} s)?"):
            print("  not moved")
            return False, "not moved: the operator did not confirm the motion at the keyboard"
        if not robot.streaming:
            robot.start()
        try:
            for label, qa, qb, T in segs:
                print(f"  {label}: {T:.1f} s ... ", end="", flush=True)
                ok, msg = robot.move_to(qb, T, settle=0.4, tol=0.003)
                print(msg)
                if not ok:
                    print(f"  STOPPED: {robot.fault or msg}. {hold_hint(mode)}")
                    log(dict(event="fault", segment=label, why=robot.fault or msg))
                    return False, f"stopped during '{label}': {robot.fault or msg}"
        except KeyboardInterrupt:
            robot.abort()
            print("\n  Ctrl-C: holding here")
            return False, "stopped by the operator (Ctrl-C); the arm holds where it is"
        return True, ""

    def print_reports(reps) -> None:
        for r in reps:
            print(f"  {r['label']:8s} {r['duration_s']:5.1f} s, joints up to {r['max_joint_deg']:.0f}°, "
                  f"links ≥ {r['min_link_z'] * 100:.0f} cm and tool ≥ {r['min_tool_z'] * 100:.0f} cm above the "
                  f"table, joint margin ≥ {r['min_margin']:.0f}°"
                  + (f", plate ≥ {r['min_board_z'] * 100:.0f} cm above the table" if "min_board_z" in r else "")
                  + (f", ≥ {r['min_cam_dist'] * 100:.0f} cm from the camera" if "min_cam_dist" in r else "")
                  + (f", line deviation {r['max_line_dev'] * 1000:.1f} mm" if r["label"] == "descend" else ""))

    def go_back() -> str:
        """Return to the pose the robot had before the first motion of this session."""
        q_now = q_current()
        if state["q_start"] is None:
            return "nothing to go back to: the robot has not moved yet"
        segs, q = [], q_now
        if state["pre"] is not None and np.max(np.abs(q - state["pre"])) > 1e-3:
            segs.append(("lift", q, state["pre"], move_duration(chain, q, state["pre"], a.vmax_joint, a.vmax_approach)))
            q = state["pre"]
        segs.append(("back", q, state["q_start"], move_duration(chain, q, state["q_start"], a.vmax_joint, a.vmax_point)))
        print("  back to the start pose: " + ", ".join(f"{s[0]} {s[3]:.1f} s" for s in segs))
        if a.dry_run:
            return "dry run: not moved"
        ok, why = execute(segs)
        if ok:
            state.update(pre=None, target=None)
            log(dict(event="back"))
            return "done: back at the start pose"
        return why

    def go_up() -> str:
        q_now = q_current()
        if state["pre"] is None:
            return "not above an object: nothing to rise from"
        if np.max(np.abs(q_now - state["pre"])) < 1e-3:
            return "already at the upper pose"
        segs = [("lift", q_now, state["pre"], move_duration(chain, q_now, state["pre"], a.vmax_joint, a.vmax_approach))]
        if a.dry_run:
            return "dry run: not moved"
        ok, why = execute(segs)
        if ok:
            log(dict(event="up"))
            return f"done: the flange rose {a.approach * 100:.0f} cm"
        return why

    def go_home() -> str:
        """Move to the home pose (--home-q): the arm out of the camera's view of the table."""
        q_now = q_current()
        if np.max(np.abs(q_now - home_q)) < math.radians(0.5):
            state.update(pre=None, target=None)
            return "already at the home pose: the camera sees the table"
        ctx = dict(table_z=state["table_z"] if state["table_z"] is not None else a.table_z, cam_pos=cam_pos)
        segs, reps, why, q = [], [], [], q_now
        if state["target"] is not None and state["pre"] is not None and np.max(np.abs(q - state["pre"])) > 1e-3:
            _, rep, w = planner.check_segment(q, state["pre"], ctx, "lift")
            segs.append(("lift", q, state["pre"], rep["duration_s"])); reps.append(rep); why += w
            q = state["pre"]
        _, rep, w = planner.check_segment(q, home_q, ctx, "home")
        segs.append(("home", q, home_q, rep["duration_s"])); reps.append(rep); why += w
        print_reports(reps)
        if why:
            print("  refused:", "; ".join(why))
            log(dict(event="home", refused=why, plan=reps))
            return "refused: " + "; ".join(why)
        if a.dry_run:
            print("  dry run: not moving")
            return "dry run: the move to the home pose was planned, not executed"
        if state["q_start"] is None:
            state["q_start"] = np.asarray(q_now, float)
        ok, w = execute(segs)
        if ok:
            state.update(pre=None, target=None)
            log(dict(event="home", plan=reps))
            return "done: the arm is at its home pose; the camera sees the table"
        return w

    def look(prompt: str, command: str = "") -> dict:
        """One SAM3 look. -> dict(ok, text (one paragraph, also for the LLM), prompt, insts, bgr, mask, image, t)."""
        note = ""
        if state["target"] is not None:
            print("  note: the arm is above the table; if it hides the objects, type 'home' first")
            note = " Note: the arm is above the table and may hide objects; go home first to see everything."
        if roi is not None and not per.set_roi(roi):
            msg = "could not set the crop on image_throttle (is d456_sam3.launch.py running?)"
            print("  " + msg)
            return dict(ok=False, text=msg)
        res, why = per.detect(prompt, n_masks=a.masks, timeout=a.detect_timeout)
        if roi is not None:
            per.set_roi(None)                 # leave the SAM3 stream as it was (sam3_console users)
        if res is None:
            print("  ", why)
            log(dict(event="detect_failed", command=command, prompt=prompt, why=why))
            return dict(ok=False, text=f"The camera / SAM3 step itself failed ({why}). This is not about the prompt: "
                                       "do not try other prompts, tell the operator.")
        bgr, depth, mask, score, pair_ms = res
        print(f"  SAM3 mask for '{prompt}' (score {score:.2f}); colour and depth paired within {pair_ms:.0f} ms")
        insts = instances(mask, depth, per.K, per.D)
        img_path = out / f"{time.strftime('%H%M%S')}_{prompt.replace(' ', '_')}.jpg"
        for d in insts:
            if d["method"]:
                pb = T_bc[:3, :3] @ np.array(d["p_cam"]) + T_bc[:3, 3]
                d["p_base"] = pb.tolist()
                d["axis_base"] = (T_bc[:3, :3] @ np.array(d["axis_cam"])).tolist()
                n_b = T_bc[:3, :3] @ np.array(d["plane_n"])
                d["table_tilt_deg"] = float(np.degrees(np.arccos(min(1.0, abs(n_b[2])))))
        # What does not lie on a level surface near the base's height is not on the table: the arm itself, its
        # calibration plate, a chair.
        n_all = len(insts)
        insts = [d for d in insts if not d["method"] or (d["table_tilt_deg"] <= a.max_table_tilt_deg
                                                         and -0.35 <= d["p_base"][2] <= 0.25)]
        off = n_all - len(insts)
        if off:
            print(f"  ignored {off} region(s) that do not lie on the table (the arm itself?)")
        if not insts:
            overlay(bgr, mask, [], -1, img_path)
            msg = f"SAM3 found nothing on the table for '{prompt}' (score {score:.2f})"
            if off:
                msg += (f"; the {off} region(s) it marked do not lie on the table (the arm itself, or something off "
                        "the table; if this happens for every object, check the hand-eye calibration)")
            print(f"  {msg}; picture: {img_path}")
            log(dict(event="not_found", command=command, prompt=prompt, image=str(img_path), off_table=off))
            return dict(ok=False, text=msg + "." + note)
        x0, y0, w0, h0 = roi if roi is not None else (0, 0, bgr.shape[1], bgr.shape[0])
        for k, d in enumerate(insts):
            d["left_pct"] = float(np.clip((d["centroid_px"][0] - x0) / w0 * 100, 0, 100))
            d["top_pct"] = float(np.clip((d["centroid_px"][1] - y0) / h0 * 100, 0, 100))
            if d["method"]:
                d["r"] = float(np.hypot(*d["p_base"][:2]))
                d["reach"] = ("ok" if a.reach_min <= d["r"] <= a.reach_max else
                              f"too close to the robot: it must be at least {a.reach_min:.2f} m away"
                              if d["r"] < a.reach_min else
                              f"too far from the robot: it must be within {a.reach_max:.2f} m")
            print(f"  [{k + 1}] {d['area_px']} px" + (
                f", base ({d['p_base'][0]:+.3f}, {d['p_base'][1]:+.3f}, {d['p_base'][2]:+.3f}) m, "
                f"length {d['length_m'] * 100:.0f} cm, table tilt {d['table_tilt_deg']:.1f}°, plane rms "
                f"{d['plane_rms_mm']:.1f} mm" if d["method"] else f": {d['why']}"))
        placed = [d for d in insts if d["method"]]
        if placed:
            state["table_z"] = float(np.median([d["p_base"][2] for d in placed]))
        tags = {id(d): [] for d in insts}
        if len(insts) >= 2:
            tags[id(min(insts, key=lambda d: d["left_pct"]))].append("leftmost")
            tags[id(max(insts, key=lambda d: d["left_pct"]))].append("rightmost")
            if len(placed) >= 2:
                tags[id(min(placed, key=lambda d: d["r"]))].append("nearest to the robot")
                tags[id(max(placed, key=lambda d: d["r"]))].append("farthest from the robot")
            tags[id(max(insts, key=lambda d: d["area_px"]))].append("largest")
        parts = []
        for k, d in enumerate(insts):
            s = f"#{k + 1}: {d['left_pct']:.0f}% from the left, {d['top_pct']:.0f}% from the top of the picture"
            if d["method"]:
                s += (f"; {d['r']:.2f} m from the robot; length {d['length_m'] * 100:.0f} cm; "
                      + ("can hover" if d["reach"] == "ok" else f"cannot hover ({d['reach']})"))
            else:
                s += "; cannot hover (no depth around it)"
            parts.append(s + (f"; tags: {', '.join(tags[id(d)])}" if tags[id(d)] else ""))
        found = dict(ok=True, prompt=prompt, score=score, insts=insts, bgr=bgr, mask=mask, image=img_path,
                     t=time.monotonic(), command=command,
                     text=f"SAM3 found {len(insts)} on the table for '{prompt}' (score {score:.2f}): "
                          + " | ".join(parts) + "." + note)
        redraw(found, -1)
        print(f"  picture: {img_path}")
        state["looks"][prompt] = found
        return found

    def redraw(found: dict, chosen: int) -> None:
        tz = [d["p_base"][2] for d in found["insts"] if d["method"]]
        overlay(found["bgr"], found["mask"], found["insts"], chosen, found["image"],
                reach=(per.K, per.D, T_bc, float(np.median(tz)), a.reach_min, a.reach_max) if tz else None)

    def hover(found: dict, k: int, command: str = "", how: str = "") -> str:
        """Plan and (after the operator's y) move above instance k (0-based) of a look. -> one-line outcome."""
        prompt, insts = found["prompt"], found["insts"]
        if not 0 <= k < len(insts):
            print(f"  only {len(insts)} instance(s)")
            return f"there is no #{k + 1}: the look for '{prompt}' found {len(insts)}"
        d = insts[k]
        redraw(found, k)
        rec = dict(event="detect", command=command, prompt=prompt, how=how, score=found["score"], chosen=k + 1,
                   instances=insts, image=str(found["image"]))
        if not d["method"]:
            print("  cannot place it:", d["why"])
            log(rec)
            return "refused: " + d["why"]
        q_now = q_current()
        table_z = float(d["p_base"][2])
        p_hover = np.array(d["p_base"]) + np.array([0, 0, a.tool_length + a.clearance])
        segs, reps, why = planner.plan(q_now, dict(p=p_hover, axis=np.array(d["axis_base"])),
                                       dict(table_z=table_z, cam_pos=cam_pos),
                                       current_pre=state["pre"] if state["target"] is not None else None)
        rec.update(hover_flange=p_hover, plan=reps, refused=why)
        print_reports(reps)
        if segs is None or why:
            print("  refused:", "; ".join(why))
            log(rec)
            return "refused: " + "; ".join(why)
        print(f"  hover: flange at ({p_hover[0]:+.3f}, {p_hover[1]:+.3f}, {p_hover[2]:+.3f}) m, "
              f"{a.tool_length + a.clearance:.2f} m above the table, pointing down")
        if a.dry_run:
            print("  dry run: not moving")
            log(rec)
            return (f"dry run: the hover above '{prompt}' #{k + 1} was planned and passed all checks, but this "
                    "session does not move the robot")
        if state["q_start"] is None:
            state["q_start"] = np.asarray(q_now, float)
        ok, why_not = execute(segs)
        if ok:
            q_end, _ = robot.joint_state()
            T_end = chain.fk(q_end)
            err = float(np.linalg.norm(T_end[:3, 3] - p_hover))
            down = float(np.degrees(np.arccos(np.clip(-T_end[2, 2], -1, 1))))
            print(f"  hovering above '{prompt}': flange {err * 1000:.1f} mm from the planned point, axis "
                  f"{down:.1f}° from vertical")
            rec.update(executed=True, final_err_mm=err * 1000, final_tilt_deg=down, q_end=q_end)
            state.update(pre=segs[-1][1], target=p_hover)
            log(rec)
            return (f"done: the flange hovers above '{prompt}' #{k + 1}, "
                    f"{(a.tool_length + a.clearance) * 100:.0f} cm above the table, pointing down")
        rec.update(executed=False, fault=robot.fault)
        if robot.fault:
            state.update(pre=None, target=None)
        log(rec)
        return why_not

    agent = None
    if a.chat:
        def tool_hover(prompt: str, k: int) -> str:
            found = state["looks"].get(prompt)
            if found is None or time.monotonic() - found["t"] > 180.0:
                found = look(prompt, command="(look before hover)")
                if not found["ok"]:
                    return found["text"]
                return ("The table was looked at again just now, the numbers may have changed. " + found["text"]
                        + " Choose with hover again.")
            return hover(found, k - 1, command=state.get("line", ""), how="LLM")

        def say(text: str) -> None:
            print(f"\nrobot> {text}")
            log(dict(event="chat_robot", text=text))

        def trace(text: str) -> None:           # the actions print their own details; show only the decisions
            if text.startswith("LLM"):
                print(f"  {text}")
            log(dict(event="chat_trace", text=text))

        agent = Agent(dict(look=lambda p: look(p, command=state.get("line", ""))["text"], hover=tool_hover,
                           up=go_up, home=go_home), say=say, trace=trace)
        print(f"dialogue: {agent.model} on {LLM_URL}. Say anything; '!' before a line = the old fixed commands "
              "(!back, !up, !home, !抓取剪刀 2)")

    while True:
        try:
            line = input("\n> ").strip()
        except (EOFError, KeyboardInterrupt):
            line = "q"
        if not line:
            continue
        if line.lower() in ("q", "quit", "exit", "退出"):
            break
        if agent is not None and not line.startswith("!"):
            state["line"] = line
            log(dict(event="chat_user", text=line))
            if agent.turn(line) == "quit":
                break
            continue
        line = line.lstrip("!").strip()
        if line.lower() in ("back", "回去", "回到起点"):
            print("  " + go_back())
            continue
        if line.lower() in ("home", "park", "让开", "回家"):
            print("  " + go_home())
            continue
        if line.lower() in ("up", "上", "抬起"):
            print("  " + go_up())
            continue
        prompt, n, how = parse_command(line, use_llm=not a.no_llm)
        if prompt is None:
            print(f"  {how}. Known: {', '.join(sorted(set(k for k in NAMES if not k.isascii())))} or an English name")
            continue
        print(f"  instrument: '{prompt}' ({how})" + (f", instance {n}" if n > 1 else ""))
        found = look(prompt, command=line)
        if found["ok"]:
            hover(found, n - 1, command=line, how=how)

    if robot.streaming:
        robot.stop()
        print("streaming stopped: the robot holds its last command")
    if rob is not cam:
        rob.close()
    cam.close()


if __name__ == "__main__":
    main()
