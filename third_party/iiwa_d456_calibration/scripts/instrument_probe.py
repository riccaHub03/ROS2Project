#!/usr/bin/env python3
"""Surgical instruments as reference objects under the camera (no robot motion).

Click points on the live colour image; each point gets its 3D position from the aligned depth: in the camera frame,
and in the robot base lbr_link_0 once a hand-eye calibration is installed (config/handeye_current.json).
Every second point closes a pair and shows the distance between the two: lay an instrument flat on the table, click
both ends, compare with a ruler. That checks intrinsics + depth now and, after the hand-eye step, the base coordinates.

  python3 scripts/instrument_probe.py        # left click = point, f = freeze/unfreeze, c = clear, s = save, q = quit

Depth at a click is the median of the valid depth pixels in a 9 x 9 window. Polished steel often has no depth; the
window then mostly sees the table right next to it, a few millimetres lower than the top of the instrument.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RESULTS = Path(os.environ.get("CALIB_RESULTS", ROOT / "results"))
sys.path.insert(0, str(ROOT))
from calib.rosio import CameraLink, Ros  # noqa: E402

WIN = 4   # half window (9 x 9)


def point_3d(depth_mm, K, D, u, v, win=WIN):
    """Pixel (u, v) of the colour image + aligned depth (uint16 mm) -> (P_cam [m] or None, valid fraction)."""
    h, w = depth_mm.shape
    ui, vi = int(round(u)), int(round(v))
    patch = depth_mm[max(vi - win, 0):min(vi + win + 1, h), max(ui - win, 0):min(ui + win + 1, w)].astype(float)
    valid = patch[patch > 0]
    frac = valid.size / max(patch.size, 1)
    if valid.size < 3:
        return None, frac
    z = float(np.median(valid)) / 1000.0
    xn = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, D).reshape(2)
    return np.array([xn[0] * z, xn[1] * z, z]), frac


def load_handeye(path):
    if not Path(path).exists():
        return None
    j = json.loads(Path(path).read_text())
    return np.array(j["T_base_color_optical"]["matrix"], float)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calib", default=str(ROOT / "config" / "handeye_current.json"))
    ap.add_argument("--points", nargs="*", default=None, help="u,v pixels: measure these on one frame, no window")
    a = ap.parse_args()
    T_bc = load_handeye(a.calib)
    ros = Ros("calib_instrument_probe")
    cam = CameraLink(ros, depth=True)
    t0 = time.monotonic()
    while (cam.info is None or not cam.depth) and time.monotonic() - t0 < 20:
        time.sleep(0.1)
    if cam.info is None or not cam.depth:
        ros.close()
        sys.exit("no colour + aligned depth: start scripts/camera.sh (and source env.sh)")
    K, D = cam.K_D()
    print("hand-eye:", f"{a.calib} (base coordinates shown)" if T_bc is not None else "none yet (camera frame only)")

    def frame_pair():
        with cam.lock:
            st, _, img = cam.color[-1]
            dst, _, dep = min(cam.depth, key=lambda d: abs(d[0] - st))
        return img, dep

    def describe(P, frac):
        s = f"cam ({P[0] * 1000:+.0f}, {P[1] * 1000:+.0f}, {P[2] * 1000:.0f}) mm"
        if T_bc is not None:
            B = T_bc[:3, :3] @ P + T_bc[:3, 3]
            s += f" | base ({B[0] * 1000:+.0f}, {B[1] * 1000:+.0f}, {B[2] * 1000:+.0f}) mm"
        if frac < 0.3:
            s += f" | depth {frac * 100:.0f}% valid"
        return s

    if a.points is not None:                     # headless: measure given pixels on one frame
        img, dep = frame_pair()
        pts = []
        for uv in a.points:
            u, v = (float(x) for x in uv.split(","))
            P, frac = point_3d(dep, K, D, u, v)
            pts.append(P)
            print(f"({u:.0f}, {v:.0f}) ->", describe(P, frac) if P is not None else "no depth")
        for i in range(0, len(pts) - 1, 2):
            if pts[i] is not None and pts[i + 1] is not None:
                print(f"distance P{i + 1}-P{i + 2}: {np.linalg.norm(pts[i] - pts[i + 1]) * 1000:.1f} mm")
        ros.close()
        return

    state = dict(points=[], frozen=None, clicks=[])

    def on_mouse(ev, x, y, flags, param):
        if ev == cv2.EVENT_LBUTTONDOWN:
            state["clicks"].append((x, y))

    cv2.namedWindow("instrument probe", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("instrument probe", 1280, 720)
    cv2.setMouseCallback("instrument probe", on_mouse)
    out = None
    try:
        while True:
            img, dep = state["frozen"] if state["frozen"] is not None else frame_pair()
            while state["clicks"]:
                u, v = state["clicks"].pop(0)
                P, frac = point_3d(dep, K, D, u, v)
                state["points"].append(dict(uv=(u, v), P=P, frac=frac))
                n = len(state["points"])
                print(f"P{n} ({u}, {v}):", describe(P, frac) if P is not None else "no depth here")
                if n % 2 == 0 and P is not None and state["points"][-2]["P"] is not None:
                    d = np.linalg.norm(P - state["points"][-2]["P"]) * 1000
                    print(f"   distance P{n - 1}-P{n}: {d:.1f} mm")
            vis = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            lines = []
            for i, p in enumerate(state["points"]):
                col = (0, 200, 255) if i % 2 == 0 else (255, 120, 0)
                cv2.circle(vis, p["uv"], 6, col, 2)
                cv2.putText(vis, f"P{i + 1}", (p["uv"][0] + 8, p["uv"][1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
                if i % 2 == 1:
                    q = state["points"][i - 1]
                    cv2.line(vis, q["uv"], p["uv"], (0, 255, 0), 2)
                    if p["P"] is not None and q["P"] is not None:
                        lines.append(f"P{i}-P{i + 1}: {np.linalg.norm(p['P'] - q['P']) * 1000:.1f} mm")
            hdr = ["click = point   f = freeze   c = clear   s = save   q = quit",
                   "FROZEN" if state["frozen"] is not None else "live"] + lines[-6:]
            for k, t in enumerate(hdr):
                y = 32 + 30 * k
                cv2.rectangle(vis, (10, y - 22), (10 + 13 * len(t), y + 8), (0, 0, 0), -1)
                cv2.putText(vis, t, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.imshow("instrument probe", vis)
            key = cv2.waitKey(30) & 0xFF
            if key == ord("q") or cv2.getWindowProperty("instrument probe", cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord("c"):
                state["points"].clear()
            if key == ord("f"):
                state["frozen"] = None if state["frozen"] is not None else (img, dep)
            if key == ord("s"):
                out = out or RESULTS / time.strftime("instrument_probe_%Y%m%d_%H%M%S")
                out.mkdir(parents=True, exist_ok=True)
                stamp = time.strftime("%H%M%S")
                cv2.imwrite(str(out / f"probe_{stamp}.png"), vis)
                rows = [dict(uv=p["uv"], P_cam_m=None if p["P"] is None else p["P"].tolist(), depth_valid=p["frac"])
                        for p in state["points"]]
                (out / f"probe_{stamp}.json").write_text(json.dumps(dict(calib=a.calib if T_bc is not None else None,
                                                                         points=rows), indent=1))
                print("saved", out / f"probe_{stamp}.png")
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        ros.close()


if __name__ == "__main__":
    main()
