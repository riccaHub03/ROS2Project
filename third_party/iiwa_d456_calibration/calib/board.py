"""Calibration boards: ChArUco (default) or a plain black-and-white chessboard. Spec, rendering, detection, pose.

Board frame for both kinds: origin at the outer corner next to corner 0, x along the rows, y along the columns,
z away from a viewer who looks at the printed side (OpenCV ChArUco convention). For a plain chessboard,
squares_x / squares_y count squares (inner corners = squares - 1) and marker_m is unused."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np

from . import se3

cv2.ocl.setUseOpenCL(False)   # findChessboardCornersSB failed with OpenCL buffer errors while the GPU was busy

DICTIONARIES = {
    "4X4_50": cv2.aruco.DICT_4X4_50,
    "4X4_100": cv2.aruco.DICT_4X4_100,
    "5X5_100": cv2.aruco.DICT_5X5_100,
    "6X6_250": cv2.aruco.DICT_6X6_250,
}


@dataclass
class BoardSpec:
    squares_x: int          # squares along the board's x (columns)
    squares_y: int          # squares along y (rows)
    square_m: float         # printed chessboard square side; measure it after printing
    marker_m: float         # printed ArUco marker side
    dictionary: str = "4X4_50"
    paper: str = "A4"
    kind: str = "charuco"   # "charuco" or "chessboard" (plain black and white squares)

    @staticmethod
    def load(path) -> "BoardSpec":
        d = json.loads(Path(path).read_text())
        return BoardSpec(**{k: d[k] for k in BoardSpec.__dataclass_fields__ if k in d})

    def save(self, path, **extra) -> None:
        Path(path).write_text(json.dumps({**asdict(self), **extra}, indent=1))

    @property
    def size_m(self):
        return self.squares_x * self.square_m, self.squares_y * self.square_m

    @property
    def n_corners(self) -> int:
        return (self.squares_x - 1) * (self.squares_y - 1)

    @property
    def centre_m(self) -> np.ndarray:
        w, h = self.size_m
        return np.array([w / 2, h / 2, 0.0])


def chessboard_points(spec: BoardSpec) -> np.ndarray:
    """Inner corners of a plain chessboard in the board frame, row-major (same layout as ChArUco corner ids)."""
    nx, ny = spec.squares_x - 1, spec.squares_y - 1
    gx, gy = np.meshgrid(np.arange(1, nx + 1), np.arange(1, ny + 1))
    return np.stack([gx.ravel() * spec.square_m, gy.ravel() * spec.square_m, np.zeros(nx * ny)], axis=1)


def cv_board(spec: BoardSpec):
    if spec.kind == "chessboard":
        raise ValueError("a plain chessboard has no ChArUco board object")
    d = cv2.aruco.getPredefinedDictionary(DICTIONARIES[spec.dictionary])
    return cv2.aruco.CharucoBoard((spec.squares_x, spec.squares_y), spec.square_m, spec.marker_m, d)


def board_image(spec: BoardSpec, px_per_m: float) -> np.ndarray:
    w, h = spec.size_m
    size = (int(round(w * px_per_m)), int(round(h * px_per_m)))
    if spec.kind == "chessboard":      # square (0, 0), next to corner 0, is black
        img = np.full((size[1], size[0]), 255, np.uint8)
        for j in range(spec.squares_y):
            for i in range(spec.squares_x):
                if (i + j) % 2 == 0:
                    x0, x1 = int(round(i * spec.square_m * px_per_m)), int(round((i + 1) * spec.square_m * px_per_m))
                    y0, y1 = int(round(j * spec.square_m * px_per_m)), int(round((j + 1) * spec.square_m * px_per_m))
                    img[y0:y1, x0:x1] = 0
        return img
    return cv_board(spec).generateImage(size, marginSize=0, borderBits=1)


class Detector:
    def __init__(self, spec: BoardSpec):
        self.spec = spec
        self.reference_dir = None          # chessboard: image direction of the board x axis in the start view
        if spec.kind == "chessboard":
            self.pattern = (spec.squares_x - 1, spec.squares_y - 1)
            self.obj_all = chessboard_points(spec)
            return
        self.board = cv_board(spec)
        dp = cv2.aruco.DetectorParameters()
        dp.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE   # charuco refines the chessboard corners itself
        dp.adaptiveThreshWinSizeMax = 53
        cp = cv2.aruco.CharucoParameters()
        cp.tryRefineMarkers = True
        cp.minMarkers = 1
        self.det = cv2.aruco.CharucoDetector(self.board, cp, dp)
        self.obj_all = np.asarray(self.board.getChessboardCorners(), float).reshape(-1, 3)

    def set_reference(self, corners) -> None:
        """Chessboard with an even number of squares in total (no colour cue for a half turn): later detections are
        ordered so that the board x axis points the same way in the image as in these corners (start pose)."""
        c = np.asarray(corners, float).reshape(self.pattern[1], self.pattern[0], 2)
        d = (c[:, -1] - c[:, 0]).mean(axis=0)
        self.reference_dir = d / (np.linalg.norm(d) + 1e-9)

    def _detect_chessboard(self, gray):
        nx, ny = self.pattern
        # ACCURACY first; on oblique or soft views it sometimes fails where the plain SB detector (sub-pixel as well)
        # succeeds (2026-11-24, photo of the lab plate at ~50 deg: found with EXHAUSTIVE alone, not with ACCURACY)
        ok = False
        for flags in (cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE,
                      cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_NORMALIZE_IMAGE, cv2.CALIB_CB_EXHAUSTIVE):
            ok, cc = cv2.findChessboardCornersSB(gray, (nx, ny), flags=flags)
            if ok:
                break
        if not ok:
            return np.zeros((0, 2)), np.zeros((0,), int), 0
        c = cc.reshape(ny, nx, 2).astype(float)
        # handedness: seen from the printed side, x (along a row) turned by +90 deg gives y (down the columns),
        # i.e. a positive cross product in image coordinates (y down). Otherwise the rows came out mirrored.
        ex, ey = c[0, -1] - c[0, 0], c[-1, 0] - c[0, 0]
        if ex[0] * ey[1] - ex[1] * ey[0] < 0:
            c = c[::-1]
        # half-turn ambiguity
        if (self.spec.squares_x + self.spec.squares_y) % 2 == 1:
            # the outer squares next to corner 0 and next to the last corner have different colours: square (0, 0)
            # (next to corner 0) is black by convention
            def outer(cn, a, b):          # centre of the outer square beyond corner cn, away from a and b
                return cn + 0.5 * (cn - a) + 0.5 * (cn - b)
            p0 = outer(c[0, 0], c[0, 1], c[1, 0])
            p1 = outer(c[-1, -1], c[-1, -2], c[-2, -1])
            g = cv2.GaussianBlur(gray, (5, 5), 0)
            h, w = g.shape

            def val(p):
                x, y = int(round(np.clip(p[0], 0, w - 1))), int(round(np.clip(p[1], 0, h - 1)))
                return float(g[y, x])
            if val(p0) > val(p1):
                c = c[::-1, ::-1]
        elif self.reference_dir is not None:
            d = (c[:, -1] - c[:, 0]).mean(axis=0)
            if float(d @ self.reference_dir) < 0:
                c = c[::-1, ::-1]
        return c.reshape(-1, 2), np.arange(nx * ny), 0

    def detect(self, image: np.ndarray):
        """-> (corners Nx2 float, ids N int, n_markers). Empty arrays if nothing found."""
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        if self.spec.kind == "chessboard":
            return self._detect_chessboard(gray)
        cc, ci, mc, mi = self.det.detectBoard(gray)
        n_markers = 0 if mi is None else len(mi)
        if ci is None or len(ci) == 0:
            return np.zeros((0, 2)), np.zeros((0,), int), n_markers
        # OpenCV 4.11's CharucoDetector returns corners about +0.5 px off the pixel-centre convention that
        # projectPoints uses (checked on exact board images: 0.49 px in x and y). A second cornerSubPix pass removes it.
        side = np.median([np.linalg.norm(m.reshape(4, 2)[0] - m.reshape(4, 2)[1]) for m in mc]) if mc else 20.0
        win = int(np.clip(side / self.spec.marker_m * self.spec.square_m * 0.2, 2, 5))
        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 100, 1e-4)
        cc = cv2.cornerSubPix(gray, cc.astype(np.float32).reshape(-1, 1, 2), (win, win), (-1, -1), crit)
        return cc.reshape(-1, 2).astype(float), ci.reshape(-1).astype(int), n_markers

    def object_points(self, ids) -> np.ndarray:
        return self.obj_all[np.asarray(ids, int)]

    def pose(self, corners, ids, K, D, min_corners: int = 8):
        """Board pose in the camera: -> dict(ok, T_cam_board, rms_px, n) using IPPE + LM refinement."""
        n = len(ids)
        if n < min_corners:
            return dict(ok=False, n=n, reason=f"only {n} corners")
        obj = self.object_points(ids).astype(np.float64)
        img = np.asarray(corners, np.float64).reshape(-1, 1, 2)
        K = np.asarray(K, float)
        D = np.asarray(D, float).reshape(-1)
        best = None
        try:
            ok, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
            cands = list(zip(rvecs, tvecs)) if ok else []
        except cv2.error:
            cands = []
        if not cands:
            ok, r, t = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok:
                return dict(ok=False, n=n, reason="solvePnP failed")
            cands = [(r, t)]
        for r, t in cands:
            r, t = cv2.solvePnPRefineLM(obj, img, K, D, r.copy(), t.copy())
            proj, _ = cv2.projectPoints(obj, r, t, K, D)
            rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img.reshape(-1, 2)) ** 2, axis=1))))
            if t.reshape(3)[2] > 0 and (best is None or rms < best[2]):
                best = (r, t, rms)
        if best is None:
            return dict(ok=False, n=n, reason="board behind camera")
        r, t, rms = best
        T = se3.from_rvec_tvec(r, t)
        normal_cam = T[:3, 2]
        view_deg = float(np.degrees(np.arccos(np.clip(abs(normal_cam @ (-T[:3, 3] / np.linalg.norm(T[:3, 3]))), 0, 1))))
        return dict(ok=True, n=n, T_cam_board=T, rms_px=rms, distance_m=float(np.linalg.norm(T[:3, 3])),
                    view_angle_deg=view_deg)


def draw(image_rgb: np.ndarray, corners, ids, K=None, D=None, T=None, axis_m=0.05) -> np.ndarray:
    out = image_rgb.copy()
    if len(ids):
        cv2.aruco.drawDetectedCornersCharuco(out, np.asarray(corners, np.float32).reshape(-1, 1, 2),
                                             np.asarray(ids, np.int32).reshape(-1, 1), (255, 0, 0))
    if T is not None and K is not None:
        r, t = se3.to_rvec_tvec(T)
        cv2.drawFrameAxes(out, np.asarray(K, float), np.asarray(D, float), r, t, axis_m, 2)
    return out
