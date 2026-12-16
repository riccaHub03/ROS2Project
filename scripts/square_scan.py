#!/usr/bin/env python3
"""Estimate the board's true square size from a hand-eye collection (reads the folder, writes nothing into it).

A printed or 3D-printed board can be 1-3 % larger or smaller than designed. A wrong square size scales every board
pose the camera measures, while the robot's motion is exact in metres, so no single camera pose explains all the
views: the pixel RMS of the solve goes up and the depth camera disagrees with the board's distance. On 2026-12-03 the
lab's 3D-printed board (designed with 21.0 mm squares) gave a CHECK verdict at 21.0 mm (pixel RMS 0.62 px,
leave-one-out median 2.6 mm, depth bias +14 mm) and GOOD at 21.45 mm (0.29 px, 0.46 mm, +4 mm).

This script solves the same samples for a range of square sizes and prints the pixel RMS and the depth bias for each.
The size with the lowest pixel RMS is the board's real size. Check it with a ruler over the whole pattern (the
7-square side) before you trust it, then solve again with it:
    python3 scripts/handeye_solve.py results/handeye_<time> --square-mm <size>

  python3 scripts/square_scan.py results/handeye_<time>                                   # +-3 % around the size used
  python3 scripts/square_scan.py results/handeye_<time> --from 20.6 --to 22.0 --step 0.1  # sizes in mm
"""
import argparse
import json
import os
import sys
from pathlib import Path

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "2")

import cv2  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))
from calib import handeye  # noqa: E402
from calib.board import BoardSpec, Detector  # noqa: E402
from calib.kin import Chain  # noqa: E402
from handeye_solve import depth_check  # noqa: E402


def solve_at(square_m, plan, raw, chain, K, D, folder):
    spec = BoardSpec(**{**plan["board"], "square_m": square_m})
    det = Detector(spec)
    samples = []
    for s in raw:
        corners, ids = np.array(s["corners"], float), np.array(s["ids"], int)
        r = det.pose(corners, ids, K, D)
        if r["ok"]:
            samples.append(dict(index=s["index"], T_base_flange=chain.fk(np.array(s["q_meas"])),
                                T_cam_board=r["T_cam_board"], obj=det.object_points(ids), img=corners, raw=s))
    if len(samples) < 6:
        return None
    rep = handeye.solve(samples, K, D, spec.centre_m)
    rms = rep["per_sample_rms_px"]                      # same outlier rule as handeye_solve.py
    lim = max(1.0, 3 * float(np.median(rms)))
    out = [samples[i]["index"] for i in np.nonzero(rms > lim)[0]]
    if out and len(samples) - len(out) >= 8:
        samples = [s for s in samples if s["index"] not in out]
        rep = handeye.solve(samples, K, D, spec.centre_m)
    depth = [d for d in (depth_check(s["raw"], folder, det, s["T_cam_board"]) for s in samples) if d]
    bias = float(np.median([d["median_mm"] for d in depth])) if depth else float("nan")
    return dict(square_mm=square_m * 1000, rms_px=float(rep["refine"]["rms_px"]), used=len(samples),
                total=len(raw), depth_bias_mm=bias, camera_xyz_m=rep["T_base_cam"][:3, 3].tolist())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", help="collection folder (results/handeye_<time>)")
    ap.add_argument("--from", dest="lo", type=float, default=None, help="smallest size, mm")
    ap.add_argument("--to", dest="hi", type=float, default=None, help="largest size, mm")
    ap.add_argument("--step", type=float, default=None, help="mm (default: 0.5 %% of the size used)")
    ap.add_argument("--json", default=None, help="also write the table to this file")
    a = ap.parse_args()
    cv2.setNumThreads(2)
    folder = Path(a.folder)
    plan = json.loads((folder / "plan.json").read_text())
    raw = [json.loads(ln) for ln in (folder / "samples.jsonl").read_text().splitlines() if ln.strip()]
    used_mm = float(plan["board"]["square_m"]) * 1000
    lo = a.lo if a.lo else round(used_mm * 0.97, 2)
    hi = a.hi if a.hi else round(used_mm * 1.03, 2)
    step = a.step if a.step else round(used_mm * 0.005, 3)
    sizes = np.round(np.arange(lo, hi + step / 2, step), 3)
    K, D = np.array(plan["K"], float), np.array(plan["D"], float)
    chain = Chain.load()
    print(f"{folder.name}: {len(raw)} samples, board file size {used_mm:.2f} mm; solving at {len(sizes)} sizes "
          f"{sizes[0]:.2f}-{sizes[-1]:.2f} mm")
    rows = []
    for s in sizes:
        r = solve_at(s / 1000, plan, raw, chain, K, D, folder)
        if r is None:
            print(f"  {s:6.2f} mm: fewer than 6 usable samples")
            continue
        rows.append(r)
        print(f"  {s:6.2f} mm: pixel RMS {r['rms_px']:.3f} px, depth bias {r['depth_bias_mm']:+5.1f} mm, "
              f"samples {r['used']}/{r['total']}", flush=True)
    if len(rows) < 3:
        sys.exit("too few sizes solved")
    rms = np.array([r["rms_px"] for r in rows])
    sq = np.array([r["square_mm"] for r in rows])
    i = int(np.argmin(rms))
    if i in (0, len(rows) - 1):
        print(f"\nlowest pixel RMS at the edge of the range ({sq[i]:.2f} mm): widen the range (--from/--to)")
        best = sq[i]
    else:
        c2, c1, _ = np.polyfit(sq[i - 1:i + 2], rms[i - 1:i + 2], 2)
        best = float(-c1 / (2 * c2)) if c2 > 0 else float(sq[i])
        print(f"\nlowest pixel RMS: {rms[i]:.3f} px at {sq[i]:.2f} mm (parabola through the 3 nearest: {best:.2f} mm), "
              f"{(best / used_mm - 1) * 100:+.1f} % against the {used_mm:.2f} mm used for the collection")
    nx, ny = plan["board"]["squares_x"], plan["board"]["squares_y"]
    print(f"check with a ruler over the whole pattern: {ny} squares = {ny * best:.1f} mm at {best:.2f} mm "
          f"({ny * used_mm:.1f} mm at {used_mm:.2f}); {nx} squares = {nx * best:.1f} mm ({nx * used_mm:.1f} mm)")
    print(f"if the ruler agrees: python3 scripts/handeye_solve.py {folder} --square-mm {best:.2f}")
    if a.json:
        Path(a.json).write_text(json.dumps(dict(folder=str(folder.resolve()), used_mm=used_mm, best_mm=best,
                                                rows=rows), indent=1))


if __name__ == "__main__":
    main()
