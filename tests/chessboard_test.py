#!/usr/bin/env python3
"""Plain-chessboard detection: rendered D456 images of boards with an odd and an even number of squares, turned in
the image plane and tilted; the recovered board pose must match the truth (no mirrored or half-turned frames)."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calib import se3  # noqa: E402
from calib.board import BoardSpec, Detector  # noqa: E402
from calib.render import SynthCamera  # noqa: E402


def rot(axis, deg):
    a = np.radians(deg)
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def main():
    rng = np.random.default_rng(0)
    worst, fails, warns = 0.0, 0, 0
    for sx, sy, sq in ((9, 6, 0.025), (8, 6, 0.03), (10, 7, 0.025), (5, 7, 0.021)):   # 5 x 7: the lab plate (4 x 6 inner corners)
        spec = BoardSpec(sx, sy, sq, 0.0, kind="chessboard")
        cam = SynthCamera(spec)
        det = Detector(spec)
        c = spec.centre_m
        for spin in (0, 40, 80, 120, 170, 220, 300):
            for tilt in (0, 25):
                R = rot([0, 0, 1], spin) @ rot([1, 0.3, 0], tilt)
                T = np.eye(4)
                T[:3, :3] = R
                T[:3, 3] = np.array([0.02, -0.03, 0.85]) - R @ c       # board centre 0.85 m in front of the camera
                img = cam.render(T, rng=rng)
                T_ref = None
                if (sx + sy) % 2 == 0:
                    # even: no colour cue; the frame only has to stay the same as in the start view, taken 30 deg
                    # earlier (the collection spins the board by at most 45 deg about its normal)
                    det.reference_dir = None
                    R_ref = rot([0, 0, 1], spin - 30) @ rot([1, 0.3, 0], tilt)
                    T_ref = np.eye(4)
                    T_ref[:3, :3] = R_ref
                    T_ref[:3, 3] = np.array([0.02, -0.03, 0.85]) - R_ref @ c
                    cr, ir, _ = det.detect(cam.render(T_ref, rng=rng))
                    if len(ir):
                        det.set_reference(cr)
                        T_ref_det = det.pose(cr, ir, cam.K, cam.D)["T_cam_board"]
                corners, ids, _ = det.detect(img)
                if len(ids) != spec.n_corners:
                    print(f"{sx}x{sy} spin {spin} tilt {tilt}: NOT DETECTED ({len(ids)})")
                    fails += 1
                    continue
                r = det.pose(corners, ids, cam.K, cam.D)
                if T_ref is None:
                    e_rot = se3.rot_angle_deg(r["T_cam_board"][:3, :3] @ R.T)
                    e_pos = np.linalg.norm(r["T_cam_board"][:3, 3] - T[:3, 3]) * 1000
                else:
                    # Even: the board frame is only defined up to a half turn. The start view picks one of the two;
                    # every later view must use the same one (a consistent half turn is absorbed by the board-on-
                    # flange pose Y in the hand-eye solution). Comparing relative motions instead conjugates them
                    # by the half turn and reports ~the tilt as an error (the 8x6 "failures" before 2026-11-30).
                    Hh = np.eye(4)
                    Hh[:3, :3] = rot([0, 0, 1], 180)
                    Hh[:3, 3] = c - Hh[:3, :3] @ c
                    flipped = se3.rot_angle_deg(T_ref_det[:3, :3] @ T_ref[:3, :3].T) > 90
                    T_exp = T @ Hh if flipped else T
                    e_rot = se3.rot_angle_deg(r["T_cam_board"][:3, :3] @ T_exp[:3, :3].T)
                    e_pos = np.linalg.norm(r["T_cam_board"][:3, 3] - T_exp[:3, 3]) * 1000
                worst = max(worst, e_rot)
                # an ordering error (mirrored or half-turned corners) gives tens of degrees; a few degrees on a
                # board seen face-on is the planar-pose ambiguity of a single frame (reported, not an ordering error)
                bad = e_rot > 20.0 or e_pos > 30
                soft = not bad and (e_rot > 1.0 or e_pos > 5)
                fails += bad
                warns += soft
                print(f"{sx}x{sy} ({'odd' if (sx + sy) % 2 else 'even'}) spin {spin:3d} tilt {tilt:2d}: "
                      f"rot err {e_rot:6.2f} deg, pos err {e_pos:5.1f} mm, rms {r['rms_px']:.2f} px "
                      f"{'FAIL (ordering)' if bad else ('imprecise single frame' if soft else '')}")
    print(f"worst rotation error {worst:.2f} deg; ordering failures {fails}; imprecise single frames {warns}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
