#!/usr/bin/env python3
"""FOR OFFLINE TESTS ONLY: a stand-in hand-eye calibration for a recorded clip, so that hover_cli can be run end to
end on mock hardware. The robot base is put on the clip's fitted table plane (plane.json from bag_to_clip) under a
chosen pixel, z up, x towards a second pixel. The numbers are invented; never install this file as
config/handeye_current.json.
    python3 demo_hover/make_test_handeye.py <clip dir> <out.json> [--base-px 1130 600] [--toward-px 740 380]
Pixels are in the clip's full 1280x720 colour image.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("clip")
    ap.add_argument("out")
    ap.add_argument("--base-px", type=float, nargs=2, default=(1130, 600))
    ap.add_argument("--toward-px", type=float, nargs=2, default=(740, 380))
    a = ap.parse_args()
    clip = Path(a.clip)
    cam = yaml.safe_load((clip / "camera.yaml").read_text())
    ic = cam["intrinsics_color"]
    K = np.array([[ic["fu"], 0, ic["ppu"]], [0, ic["fv"], ic["ppv"]], [0, 0, 1]], float)
    D = np.array(cam.get("distortion_color", {}).get("coeffs", [0] * 5), float)
    pl = json.loads((clip / "plane.json").read_text())
    n, c = np.array(pl["normal_color"], float), np.array(pl["point_color"], float)
    n = n / np.linalg.norm(n)
    if n @ c > 0:
        n = -n                                   # towards the camera = up

    def on_plane(px):
        xn = cv2.undistortPoints(np.array([[px]], np.float64), K, D).reshape(2)
        r = np.array([xn[0], xn[1], 1.0])
        return r * (n @ c) / (r @ n)

    O, P = on_plane(a.base_px), on_plane(a.toward_px)
    x = P - O
    x -= (x @ n) * n
    x /= np.linalg.norm(x)
    T_cb = np.eye(4)                             # base in the camera frame
    T_cb[:3, :3] = np.column_stack([x, np.cross(n, x), n])
    T_cb[:3, 3] = O
    T_bc = np.linalg.inv(T_cb)
    # plate like the lab's (2026-11-24 photos): 5 x 7 squares, flat on the flange face, printed side towards the
    # arm (board z = flange z), reaching ~20 cm sideways (21 mm squares).
    T_fb = np.eye(4)
    T_fb[:3, 3] = [0.035, -0.06, 0.005]
    out = {"T_base_color_optical": {"matrix": T_bc.tolist()}, "T_flange_board": {"matrix": T_fb.tolist()},
           "board": {"squares_x": 5, "squares_y": 7, "square_m": 0.021, "kind": "chessboard"},
           "note": "INVENTED for offline tests of demo_hover on a recorded clip; not a calibration",
           "clip": str(clip), "base_px": list(a.base_px), "toward_px": list(a.toward_px)}
    Path(a.out).write_text(json.dumps(out, indent=1))
    print(f"camera at {np.round(T_bc[:3, 3], 3).tolist()} m in the invented base frame; "
          f"base-to-'toward' distance {np.linalg.norm(P - O):.3f} m -> {a.out}")


if __name__ == "__main__":
    main()
