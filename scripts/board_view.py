#!/usr/bin/env python3
"""Live view for choosing the hand-eye START POSE while jogging with the smartPAD (no FRI needed, camera only).
Shows the board detection, its distance and viewing angle, and turns the frame green when the pose is a good start:
all corners visible, 0.6-1.1 m from the camera (--near/--far; camera above the table: --near 0.4 --far 0.8), viewing
angle below 30 deg, board not near the image border.
  python3 scripts/board_view.py            # q = quit"""
import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calib.board import Detector, draw  # noqa: E402
from calib.capture import load_board  # noqa: E402
from calib.rosio import CameraLink, Ros  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default=str(ROOT / "config" / "board_A4_4x6_45mm.json"))
    ap.add_argument("--square-mm", type=float, default=None)
    ap.add_argument("--near", type=float, default=0.6, help="closest good board distance, m (camera above the table: 0.4)")
    ap.add_argument("--far", type=float, default=1.1, help="farthest good board distance, m")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this many seconds (0 = until q)")
    ap.add_argument("--no-window", action="store_true")
    a = ap.parse_args()
    spec = load_board(a.board, a.square_mm)
    det = Detector(spec)
    ros = Ros("calib_board_view")
    cam = CameraLink(ros, depth=False)
    t0 = time.monotonic()
    while cam.info is None and time.monotonic() - t0 < 20:
        time.sleep(0.1)
    if cam.info is None:
        ros.close()
        sys.exit("no camera: start scripts/camera.sh (and source env.sh)")
    K, D = cam.K_D()
    w, h = cam.info.width, cam.info.height
    last, last_print = 0.0, 0.0
    try:
        while not a.seconds or time.monotonic() - t0 < a.seconds:
            st, img = cam.latest(after=last)
            if img is None:
                time.sleep(0.01)
                continue
            last = time.monotonic()
            c, ids, _ = det.detect(img)
            r = det.pose(c, ids, K, D) if len(ids) >= 6 else dict(ok=False)
            msgs, good = [], False
            if r["ok"]:
                inside = (min(c[:, 0].min(), w - c[:, 0].max()) > 0.06 * w and
                          min(c[:, 1].min(), h - c[:, 1].max()) > 0.06 * h)
                good = (len(ids) == spec.n_corners and a.near <= r["distance_m"] <= a.far and r["view_angle_deg"] < 30
                        and inside)
                msgs = [f"corners {len(ids)}/{spec.n_corners}", f"distance {r['distance_m']:.2f} m",
                        f"viewing angle {r['view_angle_deg']:.0f} deg"]
                if len(ids) < spec.n_corners:
                    msgs.append("-> show the whole board")
                if r["distance_m"] > a.far:
                    msgs.append("-> closer to the camera")
                if r["distance_m"] < a.near:
                    msgs.append("-> farther from the camera")
                if r["view_angle_deg"] >= 30:
                    msgs.append("-> turn the board toward the camera")
                if not inside:
                    msgs.append("-> move the board toward the image centre")
            else:
                msgs = [f"board not found ({len(ids)} corners)"]
            status = "GOOD START POSE" if good else "adjust"
            if time.monotonic() - last_print > 1.0:
                last_print = time.monotonic()
                print(f"{status}: " + ", ".join(msgs), flush=True)
            if not a.no_window:
                vis = draw(img, c, ids, K, D, r.get("T_cam_board"), axis_m=0.08)
                vis = cv2.cvtColor(vis, cv2.COLOR_RGB2BGR)
                col = (0, 200, 0) if good else (0, 160, 255)
                cv2.rectangle(vis, (0, 0), (w - 1, h - 1), col, 12)
                for k, m in enumerate([status] + msgs):
                    cv2.putText(vis, m, (24, 48 + 34 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
                cv2.imshow("board view (start pose)", vis)
                if (cv2.waitKey(1) & 0xFF) == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if not a.no_window:
            cv2.destroyAllWindows()
        ros.close()


if __name__ == "__main__":
    main()
