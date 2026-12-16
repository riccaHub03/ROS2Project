#!/usr/bin/env python3
"""Step 2: check the D456's factory colour intrinsics with the printed board (no robot needed).
Hold the board in front of the camera, 0.35-0.6 m away (the colour camera has no minimum range), tilted 20-45 deg
in different directions, and also near the four image corners; hold it still for a moment at each place: the script
grabs a view when the board is still, mostly visible and different from earlier views.
  python3 scripts/intrinsics_check.py                    # live, window; keys: c = grab now, d = drop last, q = finish
  python3 scripts/intrinsics_check.py --images DIR       # offline on saved PNGs (DIR/info.json = camera_info)
Result: results/intrinsics_<time>/report.json. Keeps the factory intrinsics unless our own fit differs by more than
3 sigma and 2 px and is not worse on held-out views (then writes intrinsics_own.json for --intrinsics)."""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RESULTS = Path(os.environ.get("CALIB_RESULTS", ROOT / "results"))   # tests set this to results/tests/...
sys.path.insert(0, str(ROOT))
from calib import se3  # noqa: E402
from calib.board import BoardSpec, Detector, draw  # noqa: E402

DEFAULT_BOARD = ROOT / "config" / "board_A4_4x6_45mm.json"


def view_rms(det, K, D, corners, ids):
    r = det.pose(corners, ids, K, D, min_corners=6)
    return r["rms_px"] if r["ok"] else np.nan


def evaluate(det, views, K_f, D_f, size, folds: int = 4):
    """Factory vs own calibration. Per-view PnP absorbs much of an intrinsic error, so the decision rests on the
    own fit's parameter uncertainty (OpenCV calibrateCameraExtended): use our own intrinsics only if they differ from
    the factory ones by more than 3 sigma and 2 px, and are not worse on held-out views (k-fold)."""
    obj = [det.object_points(v["ids"]).astype(np.float32) for v in views]
    img = [v["corners"].astype(np.float32).reshape(-1, 1, 2) for v in views]
    flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3          # k3 stays at the factory value
    D0 = np.zeros((5, 1))
    D0[:min(5, len(D_f)), 0] = np.asarray(D_f, float)[:5]
    fit = cv2.calibrateCameraExtended(obj, img, size, K_f.copy(), D0.copy(), flags=flags)
    rms_all, K_o, D_o, std_int = fit[0], fit[1], fit[2].reshape(-1), fit[5].ravel()
    sig = dict(fx=float(std_int[0]), fy=float(std_int[1]), cx=float(std_int[2]), cy=float(std_int[3]))
    delta = dict(fx=float(K_o[0, 0] - K_f[0, 0]), fy=float(K_o[1, 1] - K_f[1, 1]),
                 cx=float(K_o[0, 2] - K_f[0, 2]), cy=float(K_o[1, 2] - K_f[1, 2]))
    z = {k: delta[k] / max(sig[k], 1e-9) for k in delta}
    idx = np.arange(len(views))
    held_own, held_fac = [], []
    for fold in range(folds):
        tr, te = idx[idx % folds != fold], idx[idx % folds == fold]
        _, Kt, Dt, _, _ = cv2.calibrateCamera([obj[i] for i in tr], [img[i] for i in tr], size, K_f.copy(),
                                              D0.copy(), flags=flags)
        held_own += [view_rms(det, Kt, Dt.reshape(-1), views[i]["corners"], views[i]["ids"]) for i in te]
        held_fac += [view_rms(det, K_f, D_f, views[i]["corners"], views[i]["ids"]) for i in te]
    fac_rms = float(np.sqrt(np.nanmean(np.square(held_fac))))
    own_rms = float(np.sqrt(np.nanmean(np.square(held_own))))
    significant = [k for k in delta if abs(z[k]) > 3 and abs(delta[k]) > 2.0]
    use_own = bool(significant) and own_rms <= fac_rms
    return dict(n_views=len(views), factory_rms_px=fac_rms, own_fit_rms_px=float(rms_all), own_heldout_rms_px=own_rms,
                factory=dict(K=K_f.tolist(), D=list(map(float, D_f))), own=dict(K=K_o.tolist(), D=D_o.tolist()),
                delta=delta, sigma=sig, z=z, significant=significant, decision="own" if use_own else "factory")


class ViewPicker:
    def __init__(self, det, K, D, size, min_corner_frac=0.7, min_rot_deg=10, min_shift_m=0.06):
        self.det, self.K, self.D, self.size = det, K, D, size
        self.views, self.poses = [], []
        self.prev = None
        self.min_corner_frac, self.min_rot, self.min_shift = min_corner_frac, min_rot_deg, min_shift_m
        self.cells = np.zeros((3, 3), int)

    def consider(self, corners, ids, force=False):
        n_need = int(np.ceil(self.det.spec.n_corners * self.min_corner_frac))
        still = False
        if self.prev is not None and len(ids) and len(self.prev[1]):
            common, a, b = np.intersect1d(ids, self.prev[1], return_indices=True)
            if len(common) >= n_need:
                still = np.max(np.linalg.norm(corners[a] - self.prev[0][b], axis=1)) < 0.6
        self.prev = (corners, ids)
        if len(ids) < n_need or not (still or force):
            return None
        r = self.det.pose(corners, ids, self.K, self.D)
        if not r["ok"]:
            return None
        T = r["T_cam_board"]
        if not force:
            for P in self.poses:
                dt, dr = se3.pose_error(P, T)
                if dt < self.min_shift and dr < self.min_rot:
                    return None
        self.poses.append(T)
        self.views.append(dict(corners=corners.copy(), ids=ids.copy()))
        c = corners.mean(0)
        self.cells[min(2, int(c[1] / self.size[1] * 3)), min(2, int(c[0] / self.size[0] * 3))] += 1
        return r

    def drop(self):
        if self.views:
            self.views.pop()
            self.poses.pop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default=str(DEFAULT_BOARD))
    ap.add_argument("--square-mm", type=float, default=None, help="measured printed square size")
    ap.add_argument("--views", type=int, default=25)
    ap.add_argument("--images", default=None)
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--timeout", type=float, default=600)
    a = ap.parse_args()
    spec = BoardSpec.load(a.board)
    if a.square_mm:
        ratio = a.square_mm / 1000 / spec.square_m
        spec.square_m *= ratio
        spec.marker_m *= ratio
    det = Detector(spec)
    out = RESULTS / time.strftime("intrinsics_%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=False)
    if a.images:
        src = Path(a.images)
        info = json.loads((src / "info.json").read_text())
        K, D, size = np.array(info["K"]).reshape(3, 3), np.array(info["D"], float), tuple(info["size"])
        picker = ViewPicker(det, K, D, size)
        for p in sorted(src.glob("*.png")):
            im = cv2.cvtColor(cv2.imread(str(p)), cv2.COLOR_BGR2RGB)
            c, ids, _ = det.detect(im)
            picker.prev = None
            picker.consider(c, ids, force=True)
    else:
        from calib.rosio import CameraLink, Ros
        ros = Ros("calib_intrinsics")
        cam = CameraLink(ros, depth=False)
        t0 = time.monotonic()
        while cam.info is None and time.monotonic() - t0 < 20:
            time.sleep(0.1)
        if cam.info is None:
            ros.close()
            sys.exit("no camera_info: start scripts/camera.sh (and source env.sh)")
        K, D = cam.K_D()
        size = (cam.info.width, cam.info.height)
        picker = ViewPicker(det, K, D, size)
        last = 0.0
        print(f"hold the board in front of the camera; target {a.views} views (keys in the window: c grab, d drop, q finish)")
        while len(picker.views) < a.views and time.monotonic() - t0 < a.timeout:
            st, img = cam.latest(after=last)
            if img is None:
                time.sleep(0.01)
                continue
            last = time.monotonic()
            c, ids, _ = det.detect(img)
            key = -1
            if not a.no_window:
                vis = draw(img, c, ids)
                cv2.putText(vis, f"views {len(picker.views)}/{a.views}  corners {len(ids)}/{spec.n_corners}",
                            (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 0), 2)
                for i in range(3):
                    for j in range(3):
                        col = (0, 200, 0) if picker.cells[i, j] >= 2 else (200, 200, 0) if picker.cells[i, j] else (90, 90, 90)
                        cv2.rectangle(vis, (20 + j * 22, 60 + i * 22), (38 + j * 22, 78 + i * 22), col, -1)
                cv2.imshow("intrinsics check", cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
                key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("d"):
                picker.drop()
                print(f"dropped, {len(picker.views)} views")
                continue
            r = picker.consider(c, ids, force=(key == ord("c")))
            if r:
                k = len(picker.views)
                cv2.imwrite(str(out / f"view_{k:02d}.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
                print(f"view {k}: {len(ids)} corners, {r['distance_m']:.2f} m, tilt {r['view_angle_deg']:.0f} deg, "
                      f"factory rms {r['rms_px']:.2f} px")
        ros.close()
        if not a.no_window:
            cv2.destroyAllWindows()
        (out / "info.json").write_text(json.dumps(dict(K=K.tolist(), D=D.tolist(), size=list(size))))
    if len(picker.views) < 8:
        sys.exit(f"only {len(picker.views)} views: need at least 8")
    rep = evaluate(det, picker.views, K, D, size)
    rep.update(board=spec.__dict__, image_size=list(size), cells=picker.cells.tolist())
    (out / "report.json").write_text(json.dumps(rep, indent=1))
    if rep["decision"] == "own":
        (out / "intrinsics_own.json").write_text(json.dumps(dict(K=rep["own"]["K"], D=rep["own"]["D"], size=list(size))))
    d, sg = rep["delta"], rep["sigma"]
    print(f"\n{rep['n_views']} views. held-out views: factory intrinsics {rep['factory_rms_px']:.3f} px, own fit "
          f"{rep['own_heldout_rms_px']:.3f} px")
    print("own - factory: " + ", ".join(f"{k} {d[k]:+.2f} px (1 sigma {sg[k]:.2f})" for k in ("fx", "fy", "cx", "cy")))
    print("decision: keep the FACTORY intrinsics" if rep["decision"] == "factory" else
          f"decision: OWN intrinsics are clearly better -> {out / 'intrinsics_own.json'} (pass --intrinsics to the hand-eye scripts)")
    if max(rep["sigma"]["fx"], rep["sigma"]["fy"]) > 3.0:
        print(f"note: the focal length is only known to about {max(rep['sigma']['fx'], rep['sigma']['fy']):.0f} px (1 sigma): "
              "views closer to the camera (0.35-0.6 m) and tilted more (30-45 deg) constrain it better than more views")
    if picker.cells.min() == 0:
        print("note: some image regions had no view (grid in report.json); for a stronger check cover the corners too")
    print(f"saved {out}")


if __name__ == "__main__":
    main()
