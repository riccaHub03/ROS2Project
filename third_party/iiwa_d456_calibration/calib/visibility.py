"""Will the camera see the whole board at a robot pose?

On 2026-12-03 (first real collection) the forearm and wrist hid part of the board at some planned poses; one pose
per collection then gave a wrong detection. This module predicts that before the robot moves:
- line of sight from the camera centre to the board's pattern outline and inner corners, tested against the arm's
  links modelled as capsules between consecutive joint frames;
- the board's distance to the image border.
It needs a camera pose in the robot base (an earlier calibration) and the board's pose on the flange.
"""
from __future__ import annotations

import cv2
import numpy as np

from . import se3
from .board import BoardSpec, chessboard_points

# (from link frame, to link frame, capsule radius m). The iiwa 7 R800 link bodies are 0.12-0.15 m across; the
# radii include about 1 cm of margin. Checked on the 36 poses of 2026-12-03: the pose whose detection failed in both
# collections had -2.5 cm (forearm A5-A6); poses the operator saw partly covered had -0.8 to -1.3 cm; the limit is
# -0.5 cm. The segment from lbr_link_7 to the flange is left out: the board is fixed to it.
CAPSULES = [
    ("lbr_link_1", "lbr_link_2", 0.08), ("lbr_link_2", "lbr_link_3", 0.08), ("lbr_link_3", "lbr_link_4", 0.075),
    ("lbr_link_4", "lbr_link_5", 0.075), ("lbr_link_5", "lbr_link_6", 0.075), ("lbr_link_6", "lbr_link_7", 0.06),
]


def seg_seg_dist(p1, q1, p2, q2) -> float:
    """Shortest distance between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    eps = 1e-12
    if a <= eps and e <= eps:
        return float(np.linalg.norm(r))
    if a <= eps:
        s, t = 0.0, np.clip(f / e, 0.0, 1.0)
    else:
        c = d1 @ r
        if e <= eps:
            t, s = 0.0, np.clip(-c / a, 0.0, 1.0)
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = np.clip((b * f - c * e) / den, 0.0, 1.0) if den > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t, s = 0.0, np.clip(-c / a, 0.0, 1.0)
            elif t > 1.0:
                t, s = 1.0, np.clip((b - c) / a, 0.0, 1.0)
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))


def board_test_points(spec: BoardSpec) -> np.ndarray:
    """Pattern outline (4 corners + edge midpoints) and the inner corners, in the board frame."""
    w, h = spec.size_m
    outline = np.array([[0, 0, 0], [w, 0, 0], [w, h, 0], [0, h, 0],
                        [w / 2, 0, 0], [w, h / 2, 0], [w / 2, h, 0], [0, h / 2, 0]], float)
    return np.vstack([outline, chessboard_points(spec)])


class Visibility:
    def __init__(self, chain, T_base_cam, T_flange_board, spec: BoardSpec, K, D, image_size=(1280, 720),
                 min_clearance_m: float = -0.005, min_border_px: float = 25.0, max_view_deg: float = 55.0,
                 stop_before_board_m: float = 0.01):
        self.chain = chain
        self.T_base_cam = np.asarray(T_base_cam, float)
        self.T_cam_base = se3.inv(self.T_base_cam)
        self.Y = np.asarray(T_flange_board, float)
        self.spec = spec
        self.K, self.D = np.asarray(K, float), np.asarray(D, float)
        self.w, self.h = image_size
        self.min_clearance = min_clearance_m
        self.min_border = min_border_px
        self.max_view = max_view_deg
        self.stop = stop_before_board_m
        self.pts = board_test_points(spec)

    @staticmethod
    def from_calibration(chain, cal: dict, image_size=(1280, 720), **kw) -> "Visibility":
        """cal = the JSON written by handeye_solve.py (handeye.json / config/handeye_current.json)."""
        return Visibility(chain, np.array(cal["T_base_color_optical"]["matrix"], float),
                          np.array(cal["T_flange_board"]["matrix"], float), BoardSpec(**cal["board"]),
                          cal["K"], cal["D"], image_size, **kw)

    def check(self, q) -> dict:
        """-> dict(ok, clearance_m, link, border_px, view_deg, why)."""
        L = self.chain.links(q)
        T_bb = L[self.chain.tip] @ self.Y
        P = (T_bb[:, :3] @ self.pts.T + T_bb[:, 3:4]).T[:, :3]          # board test points in the base frame
        C = self.T_base_cam[:3, 3]
        clear, worst = np.inf, ""
        for a, b, r in CAPSULES:
            A, B = L[a][:3, 3], L[b][:3, 3]
            for p in P:
                v = p - C
                n = np.linalg.norm(v)
                end = C + v * max(0.0, (n - self.stop) / n)
                d = seg_seg_dist(A, B, C, end) - r
                if d < clear:
                    clear, worst = d, f"{a}-{b}"
        T_cb = self.T_cam_base @ T_bb
        rv, tv = se3.to_rvec_tvec(T_cb)
        uv, _ = cv2.projectPoints(self.pts[:8].reshape(-1, 1, 3), rv, tv, self.K, self.D)
        uv = uv.reshape(-1, 2)
        border = float(np.min(np.r_[uv[:, 0], self.w - 1 - uv[:, 0], uv[:, 1], self.h - 1 - uv[:, 1]]))
        if np.any((T_cb[:3, :3] @ self.pts[:8].T + T_cb[:3, 3:4])[2] <= 0.05):
            border = -1.0
        centre = T_cb @ np.r_[self.spec.centre_m, 1.0]
        normal = T_cb[:3, 2]
        view = float(np.degrees(np.arccos(abs(normal @ centre[:3]) / np.linalg.norm(centre[:3]))))
        why = []
        if clear < self.min_clearance:
            why.append(f"the arm ({worst}) would hide the board (line of sight {clear * 100:+.1f} cm)")
        if border < self.min_border:
            why.append(f"board {border:.0f} px from the image border")
        if view > self.max_view:
            why.append(f"viewing angle {view:.0f} deg")
        return dict(ok=not why, clearance_m=float(clear), link=worst, border_px=border, view_deg=view,
                    why="; ".join(why))
