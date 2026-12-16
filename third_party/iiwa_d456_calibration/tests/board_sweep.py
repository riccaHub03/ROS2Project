#!/usr/bin/env python3
"""Choose the printed board: render candidate ChArUco boards with a D456-like camera (1280x720, fx 644) over the
distances and tilts of the eye-to-hand cell, and report detection rate and single-view pose error.
Usage: python3 tests/board_sweep.py OUT_DIR"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calib import se3  # noqa: E402
from calib.board import BoardSpec, Detector  # noqa: E402
from calib.render import SynthCamera  # noqa: E402

CANDIDATES = {
    "A4 5x7 35mm": BoardSpec(5, 7, 0.035, 0.026, "4X4_50", "A4"),
    "A4 4x6 45mm": BoardSpec(4, 6, 0.045, 0.034, "4X4_50", "A4"),
    "A3 5x7 50mm": BoardSpec(5, 7, 0.050, 0.037, "4X4_50", "A3"),
    "A3 6x8 45mm": BoardSpec(6, 8, 0.045, 0.034, "4X4_50", "A3"),
}
DISTANCES = [0.6, 0.8, 1.0, 1.15, 1.3]
TILTS = [0, 20, 35, 50]
TRIALS = 12


def main(out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(7)
    rows = []
    for name, spec in CANDIDATES.items():
        cam, det = SynthCamera(spec), Detector(spec)
        for z in DISTANCES:
            for tilt in TILTS:
                ok_n, frac, te, re, rms = 0, [], [], [], []
                for _ in range(TRIALS):
                    axis = rng.normal(size=2)
                    axis /= np.linalg.norm(axis)
                    R = se3.rotvec_to_R(np.r_[axis, 0] * np.radians(tilt)) @ se3.rot_z(rng.uniform(-np.pi, np.pi))
                    # board centre somewhere in the middle 60 % of the image at depth z
                    u = rng.uniform(0.2, 0.8) * cam.size[0]
                    v = rng.uniform(0.2, 0.8) * cam.size[1]
                    ray = np.linalg.inv(cam.K) @ np.array([u, v, 1.0])
                    centre = ray / ray[2] * z
                    T = se3.make_T(R, centre - R @ spec.centre_m)
                    img = cam.render(T, rng=rng)
                    c, ids, _ = det.detect(img)
                    frac.append(len(ids) / spec.n_corners)
                    r = det.pose(c, ids, cam.K, cam.D)
                    if r["ok"]:
                        ok_n += 1
                        e = se3.pose_error(T, r["T_cam_board"])
                        te.append(e[0] * 1000)
                        re.append(e[1])
                        rms.append(r["rms_px"])
                rows.append(dict(board=name, z=z, tilt=tilt, success=ok_n / TRIALS, corners=float(np.mean(frac)),
                                 t_mm_med=float(np.median(te)) if te else None,
                                 r_deg_med=float(np.median(re)) if re else None,
                                 rms_px=float(np.median(rms)) if rms else None))
                print(f"{name:12s} z {z:.2f} tilt {tilt:2d}: ok {ok_n:2d}/{TRIALS} corners {np.mean(frac):.2f}"
                      + (f" t {np.median(te):5.1f} mm r {np.median(re):4.2f} deg rms {np.median(rms):.2f}" if te else ""),
                      flush=True)
    (out / "board_sweep.json").write_text(json.dumps(rows, indent=1))
    lines = ["| board | success (all cells) | success z>=1.15 | success tilt 50 | median t mm | median r deg |",
             "| --- | --- | --- | --- | --- | --- |"]
    for name in CANDIDATES:
        rs = [r for r in rows if r["board"] == name]
        far = [r for r in rs if r["z"] >= 1.15]
        steep = [r for r in rs if r["tilt"] == 50]
        t = [r["t_mm_med"] for r in rs if r["t_mm_med"] is not None]
        a = [r["r_deg_med"] for r in rs if r["r_deg_med"] is not None]
        lines.append(f"| {name} | {np.mean([r['success'] for r in rs]):.2f} | {np.mean([r['success'] for r in far]):.2f}"
                     f" | {np.mean([r['success'] for r in steep]):.2f} | {np.median(t):.1f} | {np.median(a):.2f} |")
    (out / "board_sweep.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "results/board_sweep")
