"""Synthetic camera for offline tests: renders the printed board (on white paper) at a known pose."""
from __future__ import annotations

import cv2
import numpy as np

from .board import BoardSpec, Detector, board_image

PAPER_M = {"A4": (0.297, 0.210), "A3": (0.420, 0.297)}

# D456 colour at 1280x720 (fx 644 from the 11-19 live check scaled from 848x480 fx 426.7; typical small distortion)
D456_K_1280 = np.array([[644.0, 0.0, 641.0], [0.0, 643.4, 376.5], [0.0, 0.0, 1.0]])
D456_D_1280 = np.array([-0.055, 0.066, -0.0007, 0.0006, -0.021])
D456_SIZE_1280 = (1280, 720)


class SynthCamera:
    def __init__(self, spec: BoardSpec, K=D456_K_1280, D=D456_D_1280, size=D456_SIZE_1280, px_per_m=6000.0):
        self.spec, self.K, self.D, self.size = spec, np.asarray(K, float), np.asarray(D, float), tuple(size)
        img = board_image(spec, px_per_m)
        pw, ph = PAPER_M.get(spec.paper, spec.size_m)
        if pw < ph:
            pw, ph = ph, pw
        bw, bh = spec.size_m
        if bw < bh:   # portrait board on landscape paper
            pw, ph = ph, pw
        W, H = int(round(pw * px_per_m)), int(round(ph * px_per_m))
        paper = np.full((H, W), 255, np.uint8)
        y0, x0 = (H - img.shape[0]) // 2, (W - img.shape[1]) // 2
        paper[y0:y0 + img.shape[0], x0:x0 + img.shape[1]] = img
        self.paper = paper
        self.px_per_m = px_per_m
        # paper pixel <- board object point (x, y, 0): OpenCV's board image has x right, y down, origin at the
        # top-left square corner; pixel-centre convention puts the left edge of pixel 0 at -0.5
        sx, sy = img.shape[1] / bw, img.shape[0] / bh
        self.H_paper_from_obj = np.array([[sx, 0, x0 - 0.5], [0, sy, y0 - 0.5], [0, 0, 1.0]])
        det = Detector(spec)
        small = cv2.resize(paper, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)
        if len(det.detect(small)[1]) < spec.n_corners * 0.9:
            raise RuntimeError("could not read the rendered board back")
        self._dist_map = None

    def _distortion_maps(self):
        if self._dist_map is None:
            w, h = self.size
            u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
            pts = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
            und = cv2.undistortPointsIter(pts, self.K, self.D, None, self.K,
                                          (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-6))
            und = und.reshape(h, w, 2)
            self._dist_map = (und[..., 0].astype(np.float32), und[..., 1].astype(np.float32))
        return self._dist_map

    def render(self, T_cam_board: np.ndarray, rng=None, noise_dn: float = 2.0, blur_px: float = 0.7,
               background: int = 70, gain: float = 0.85) -> np.ndarray:
        """-> RGB uint8 image (D456-like), board pose T_cam_board (board frame = OpenCV object points)."""
        rng = np.random.default_rng(0) if rng is None else rng
        w, h = self.size
        if T_cam_board[2, 3] <= 0.05:
            return np.full((h, w, 3), background, np.uint8)
        R, t = T_cam_board[:3, :3], T_cam_board[:3, 3]
        H_cam_from_obj = self.K @ np.column_stack([R[:, 0], R[:, 1], t])
        H = H_cam_from_obj @ np.linalg.inv(self.H_paper_from_obj)
        # behind-camera guard: every paper corner must project in front
        ph, pw = self.paper.shape
        corners = np.array([[0, 0, 1], [pw, 0, 1], [pw, ph, 1], [0, ph, 1]], float).T
        obj = np.linalg.inv(self.H_paper_from_obj) @ corners
        obj /= obj[2]
        z = (R @ np.vstack([obj[:2], np.zeros(4)]) + t[:, None])[2]
        ideal = np.full((h, w), float(background), np.float32)
        if np.all(z > 0.05):
            # pre-shrink the paper to about 2 paper pixels per camera pixel so the warp does not alias
            paper = self.paper.astype(np.float32)
            scale = self.K[0, 0] / float(np.mean(z)) / self.px_per_m
            if scale < 0.5:
                f = scale * 2.0
                paper = cv2.resize(paper, None, fx=f, fy=f, interpolation=cv2.INTER_AREA)
                fx_, fy_ = paper.shape[1] / self.paper.shape[1], paper.shape[0] / self.paper.shape[0]
                Hs = np.array([[1 / fx_, 0, 0.5 / fx_ - 0.5], [0, 1 / fy_, 0.5 / fy_ - 0.5], [0, 0, 1]])
                H = H @ Hs
            warped = cv2.warpPerspective(paper, H, (w, h), flags=cv2.INTER_LINEAR,
                                         borderMode=cv2.BORDER_CONSTANT, borderValue=-1.0)
            mask = warped >= 0
            # matte paper: brightness falls with the viewing angle
            shade = gain * (0.55 + 0.45 * abs(R[2, 2]))
            ideal[mask] = warped[mask] * shade + 10.0
        if np.any(self.D):
            mx, my = self._distortion_maps()
            ideal = cv2.remap(ideal, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        if blur_px > 0:
            ideal = cv2.GaussianBlur(ideal, (0, 0), blur_px)
        ideal = ideal + rng.normal(0, noise_dn, ideal.shape)
        g = np.clip(ideal, 0, 255).astype(np.uint8)
        return np.dstack([g, g, g])
