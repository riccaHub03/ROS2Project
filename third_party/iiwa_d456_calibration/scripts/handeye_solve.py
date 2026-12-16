#!/usr/bin/env python3
"""Step 4: solve the eye-to-hand calibration from a collection folder.
  python3 scripts/handeye_solve.py results/handeye_<time>             # -> results/handeye_<time>/solve_<time>/
  python3 scripts/handeye_solve.py results/handeye_<time> --install   # also make it the current calibration
                                                                       # (config/handeye_current.json; old one kept in config/history/)
  python3 scripts/handeye_solve.py results/handeye_<time> --square-mm 21.45   # the board's squares were not the size
                                                                       # recorded at collection (see scripts/square_scan.py)
Reports pixel RMS, leave-one-out errors, the spread of the classic solvers, the camera position uncertainty, and the
D456 depth bias on the board (aligned depth vs the board plane from the colour image)."""
import argparse
import json
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calib import handeye, se3  # noqa: E402
from calib.board import BoardSpec, Detector  # noqa: E402
from calib.kin import Chain  # noqa: E402

# the sorting simulation places the robot base at this point of its world frame (world_carry_or_towel_v1), axes aligned
SIM_WORLD_FROM_BASE_XYZ = [0.02, -0.10, 0.202]


def depth_check(sample, folder, det, T_cam_board):
    if not sample.get("depth"):
        return None
    dimg = cv2.imread(str(folder / sample["depth"]), cv2.IMREAD_UNCHANGED)
    if dimg is None:
        return None
    obj = det.object_points(sample["ids"])
    z_pred = (T_cam_board[:3, :3] @ obj.T + T_cam_board[:3, 3:4])[2]
    diffs = []
    for (u, v), z in zip(np.asarray(sample["corners"]), z_pred):
        u, v = int(round(u)), int(round(v))
        win = dimg[max(v - 3, 0):v + 4, max(u - 3, 0):u + 4].astype(float)
        win = win[win > 0]
        if len(win) >= 10:
            diffs.append(np.median(win) / 1000.0 - z)
    if len(diffs) < 5:
        return None
    return dict(n=len(diffs), median_mm=float(np.median(diffs) * 1000), distance_m=float(np.mean(z_pred)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--intrinsics", default=None, help="intrinsics_own.json (default: those used for collection)")
    ap.add_argument("--install", action="store_true")
    ap.add_argument("--no-loo", action="store_true")
    ap.add_argument("--square-mm", type=float, default=None,
                    help="board square size (mm) to use instead of the one recorded at collection time")
    a = ap.parse_args()
    folder = Path(a.folder)
    plan = json.loads((folder / "plan.json").read_text())
    samples_raw = [json.loads(ln) for ln in (folder / "samples.jsonl").read_text().splitlines() if ln.strip()]
    board = dict(plan["board"])
    if a.square_mm:
        print(f"board squares: {a.square_mm:.2f} mm (--square-mm; the collection recorded "
              f"{board['square_m'] * 1000:.2f} mm)")
        board["square_m"] = a.square_mm / 1000.0
    spec = BoardSpec(**board)
    det = Detector(spec)
    K, D = np.array(plan["K"], float), np.array(plan["D"], float)
    intr = plan.get("intrinsics", "factory")
    if a.intrinsics:
        j = json.loads(Path(a.intrinsics).read_text())
        K, D, intr = np.array(j["K"], float), np.array(j["D"], float), a.intrinsics
    chain = Chain.load()
    samples = []
    for s in samples_raw:
        corners, ids = np.array(s["corners"], float), np.array(s["ids"], int)
        r = det.pose(corners, ids, K, D)
        if not r["ok"]:
            continue
        samples.append(dict(index=s["index"], label=s["label"], T_base_flange=chain.fk(np.array(s["q_meas"])),
                            T_cam_board=r["T_cam_board"], obj=det.object_points(ids), img=corners, raw=s))
    if len(samples) < 6:
        sys.exit(f"only {len(samples)} usable samples: collect more")
    # rotation diversity: the angles between flange orientations must not all be small or about one axis
    Rs = [s["T_base_flange"][:3, :3] for s in samples]
    rel = [se3.rot_angle_deg(Rs[0].T @ R) for R in Rs[1:]]
    rep = handeye.solve(samples, K, D, spec.centre_m)
    rms = rep["per_sample_rms_px"]
    lim = max(1.0, 3 * float(np.median(rms)))
    outliers = [samples[i]["index"] for i in np.nonzero(rms > lim)[0]]
    if outliers and len(samples) - len(outliers) >= 8:
        kept = [s for s in samples if s["index"] not in outliers]
        rep = handeye.solve(kept, K, D, spec.centre_m)
        samples_used = kept
    else:
        samples_used = samples
    X, Y = rep["X"], rep["Y"]
    loo = None
    if not a.no_loo:
        l_rms, l_cen, l_shift = handeye.leave_one_out(samples_used, K, D, X, Y, spec.centre_m)
        loo = dict(rms_px_median=float(np.median(l_rms)), rms_px_max=float(l_rms.max()),
                   board_centre_mm_median=float(np.median(l_cen)), board_centre_mm_max=float(l_cen.max()),
                   camera_shift_mm_max=float(l_shift.max()))
    depth = [d for d in (depth_check(s["raw"], folder, det, s["T_cam_board"]) for s in samples_used) if d]
    depth_summary = None
    if depth:
        med = np.array([d["median_mm"] for d in depth])
        depth_summary = dict(samples=len(depth), bias_mm_median=float(np.median(med)),
                             bias_mm_range=[float(med.min()), float(med.max())],
                             distance_m_range=[float(min(d["distance_m"] for d in depth)),
                                               float(max(d["distance_m"] for d in depth))])
    T_bc = rep["T_base_cam"]
    T_cl_co = plan.get("T_camera_link_color_optical")
    T_b_link = T_bc @ se3.inv(np.array(T_cl_co)) if T_cl_co else None
    T_w_b = se3.make_T(np.eye(3), SIM_WORLD_FROM_BASE_XYZ)
    # verdict
    reasons = []
    sig = rep["refine"]["cam_pos_sigma_mm"]
    if rep["refine"]["rms_px"] > 0.6:
        reasons.append(f"pixel RMS {rep['refine']['rms_px']:.2f} > 0.6 px")
    if loo and loo["board_centre_mm_median"] > 2.5:
        reasons.append(f"leave-one-out board error median {loo['board_centre_mm_median']:.1f} mm > 2.5")
    if loo and loo["board_centre_mm_max"] > 6:
        reasons.append(f"leave-one-out board error max {loo['board_centre_mm_max']:.1f} mm > 6")
    if max(sig) > 1.5:
        reasons.append(f"camera position 1-sigma {max(sig):.1f} mm > 1.5")
    if max(rel) < 25:
        reasons.append(f"flange orientations span only {max(rel):.0f} deg")
    if len(samples_used) < 10:
        reasons.append(f"only {len(samples_used)} samples")
    verdict = "GOOD" if not reasons else "CHECK"
    stamp = time.strftime("%Y%m%d_%H%M%S")
    sol = folder / f"solve_{stamp}"
    sol.mkdir()
    result = dict(
        created=time.strftime("%Y-%m-%d %H:%M:%S"), collection=str(folder.resolve()), verdict=verdict,
        verdict_reasons=reasons, intrinsics=intr, K=K.tolist(), D=D.tolist(), board=spec.__dict__,
        board_square_mm_override=a.square_mm,
        base_frame="lbr_link_0", camera_frame=plan.get("camera_frame", "camera_color_optical_frame"),
        T_base_color_optical=se3.T_to_dict(T_bc),
        T_base_camera_link=None if T_b_link is None else se3.T_to_dict(T_b_link),
        T_flange_board=se3.T_to_dict(Y),
        sim_world=dict(note="sorting simulation convention: world = robot base shifted by base_xyz_m, axes aligned "
                            "(world_carry_or_towel_v1); check against the real cell before use",
                       base_xyz_m=SIM_WORLD_FROM_BASE_XYZ, T_world_color_optical=se3.T_to_dict(T_w_b @ T_bc)),
        metrics=dict(samples_used=len(samples_used), samples_total=len(samples_raw), outliers_removed=outliers,
                     rms_px=rep["refine"]["rms_px"], per_sample_rms_px=rep["per_sample_rms_px"].tolist(),
                     camera_position_sigma_mm=sig, camera_rotation_sigma_deg=rep["refine"]["cam_rot_sigma_deg"],
                     consistency_mm_deg_median=np.median(rep["consistency"], axis=0).tolist(),
                     classic_best=rep["best_start"], classic_spread=rep["classic_spread"],
                     classic=dict((k, v.get("rms_px")) for k, v in rep["starts"].items()),
                     flange_rotation_span_deg=float(max(rel)), leave_one_out=loo, depth_on_board=depth_summary),
    )
    (sol / "handeye.json").write_text(json.dumps(result, indent=1))
    p, q = T_b_link if T_b_link is not None else T_bc, None
    child = "camera_link" if T_b_link is not None else result["camera_frame"]
    q = se3.R_to_quat_xyzw(p[:3, :3])
    (sol / "static_tf.sh").write_text(
        "#!/usr/bin/env bash\n# publish the calibrated camera pose: lbr_link_0 -> " + child + "\n"
        f"exec ros2 run tf2_ros static_transform_publisher --x {p[0, 3]:.6f} --y {p[1, 3]:.6f} --z {p[2, 3]:.6f} "
        f"--qx {q[0]:.8f} --qy {q[1]:.8f} --qz {q[2]:.8f} --qw {q[3]:.8f} --frame-id lbr_link_0 --child-frame-id {child}\n")
    (sol / "static_tf.sh").chmod(0o755)
    # overlay sheet: detected (green) vs model (red) corners
    tiles = []
    for s in samples_used[:12]:
        img = cv2.imread(str(folder / s["raw"]["image"]))
        if img is None:
            continue
        T = X @ s["T_base_flange"] @ Y
        rv, tv = se3.to_rvec_tvec(T)
        pr, _ = cv2.projectPoints(s["obj"], rv, tv, K, D)
        for (u, v) in s["img"]:
            cv2.circle(img, (int(round(u)), int(round(v))), 6, (0, 255, 0), 2)
        for (u, v) in pr.reshape(-1, 2):
            cv2.drawMarker(img, (int(round(u)), int(round(v))), (0, 0, 255), cv2.MARKER_CROSS, 10, 2)
        c = s["img"].mean(0).astype(int)
        x0, y0 = np.clip(c[0] - 240, 0, img.shape[1] - 480), np.clip(c[1] - 180, 0, img.shape[0] - 360)
        tile = img[y0:y0 + 360, x0:x0 + 480].copy()
        cv2.putText(tile, f"pose {s['index']}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        tiles.append(tile)
    if tiles:
        while len(tiles) % 4:
            tiles.append(np.zeros_like(tiles[0]))
        rows = [np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]
        cv2.imwrite(str(sol / "overlay_detected_green_model_red.jpg"), np.vstack(rows))
    # summary
    xyz = T_bc[:3, 3]
    lines = [f"verdict: {verdict}" + ("" if not reasons else "  (" + "; ".join(reasons) + ")"),
             f"samples used {len(samples_used)}/{len(samples_raw)}" + (f", outliers removed {outliers}" if outliers else ""),
             f"camera (colour optical frame) in lbr_link_0: x {xyz[0]:.4f} y {xyz[1]:.4f} z {xyz[2]:.4f} m, "
             f"distance from the base {np.linalg.norm(xyz):.3f} m",
             f"pixel RMS {rep['refine']['rms_px']:.3f} px; camera 1-sigma {np.round(sig, 2).tolist()} mm, "
             f"{rep['refine']['cam_rot_sigma_deg']:.3f} deg; classic solvers spread {rep['classic_spread']['max_mm']:.1f} mm "
             f"{rep['classic_spread']['max_deg']:.2f} deg (best start: {rep['best_start']})",
             f"flange orientations span {max(rel):.0f} deg",
             f"board: {spec.squares_x} x {spec.squares_y} squares of {spec.square_m * 1000:.2f} mm"
             + (" (--square-mm)" if a.square_mm else "")]
    if loo:
        lines.append(f"leave-one-out: board centre error median {loo['board_centre_mm_median']:.2f} mm, max "
                     f"{loo['board_centre_mm_max']:.2f} mm; pixel RMS median {loo['rms_px_median']:.2f} px")
    if depth_summary:
        lines.append(f"D456 depth on the board: median bias {depth_summary['bias_mm_median']:+.1f} mm (range "
                     f"{depth_summary['bias_mm_range'][0]:+.1f} .. {depth_summary['bias_mm_range'][1]:+.1f}) at "
                     f"{depth_summary['distance_m_range'][0]:.2f}-{depth_summary['distance_m_range'][1]:.2f} m")
    if (verdict != "GOOD" and rep["refine"]["rms_px"] > 0.45 and depth_summary
            and abs(depth_summary["bias_mm_median"]) > 8):
        # 2026-12-03: a board printed 2 % larger than designed gave 0.62 px and +14 mm here (GOOD at the true size)
        lines.append(f"hint: a high pixel RMS together with a depth bias of {depth_summary['bias_mm_median']:+.0f} mm "
                     f"often means the board's squares are not {spec.square_m * 1000:.2f} mm: "
                     f"python3 scripts/square_scan.py {folder}")
    (sol / "summary.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"saved {sol}")
    if a.install:
        cur = ROOT / "config" / "handeye_current.json"
        if cur.exists():
            hist = ROOT / "config" / "history"
            hist.mkdir(exist_ok=True)
            shutil.copy2(cur, hist / f"handeye_replaced_{stamp}.json")
        shutil.copy2(sol / "handeye.json", cur)
        print(f"installed as {cur}")
    else:
        print(f"to use it: python3 scripts/handeye_solve.py {folder} --install   (or copy {sol / 'handeye.json'})")


if __name__ == "__main__":
    main()
