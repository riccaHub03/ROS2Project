#!/usr/bin/env python3
"""Step 5: check the hand-eye calibration on the robot.
  python3 scripts/handeye_verify.py            # live overlay: robot skeleton (yellow) and the board as the
                                               # calibration predicts it (red) on the camera image; q = quit
  python3 scripts/handeye_verify.py --move     # held-out test: 6 NEW poses (not used for calibration) around the
                                               # current pose, same safety limits as the collection; table of errors
  python3 scripts/handeye_verify.py --move --aut   # robot in AUT: asks for y, counts down 3 s
Uses config/handeye_current.json unless --calib is given. Needs the same set-up as step 3 (camera, driver,
LBRServer; T1: enabling + Start held; the board still on the flange for the numbers)."""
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
from calib.board import BoardSpec, Detector  # noqa: E402
from calib.capture import capture  # noqa: E402
from calib.kin import Chain  # noqa: E402
from calib.plan import move_duration, plan_poses  # noqa: E402
from calib.rosio import CameraLink, RobotLink, Ros  # noqa: E402
from calib.safety import check_mode, confirm, hold_hint  # noqa: E402
from calib.visibility import Visibility  # noqa: E402

VERIFY_SET = [
    (10, 10, 20, (0, 0, 0)), (-10, -5, -60, (0, 0, 0)), (25, 0, 0, (0, 0, 0)), (0, 25, 0, (0, 0, 0)),
    (-12, 12, 70, (0, 0, 0)), (5, -20, -20, (0.05, 0.05, 0)),
]
SKELETON = ["lbr_link_0", "lbr_link_1", "lbr_link_2", "lbr_link_3", "lbr_link_4", "lbr_link_5", "lbr_link_6",
            "lbr_link_7", "lbr_link_ee"]


def T_from(d):
    return np.array(d["matrix"], float)


def order_like_model(X, Y, T_bf, det, corners, ids, K, D):
    """Plain chessboard with an even number of squares: a half turn gives the same pattern. Keep the corner order
    that matches the calibrated model's prediction (the other one would be 180 deg off)."""
    if det.spec.kind != "chessboard" or (det.spec.squares_x + det.spec.squares_y) % 2 == 1 or len(ids) == 0:
        return corners
    T = X @ T_bf @ Y
    rv, tv = se3.to_rvec_tvec(T)
    proj, _ = cv2.projectPoints(det.object_points(ids), rv, tv, K, D)
    proj = proj.reshape(-1, 2)
    c = np.asarray(corners, float)
    return c if np.mean(np.linalg.norm(proj - c, axis=1)) <= np.mean(np.linalg.norm(proj - c[::-1], axis=1)) else c[::-1]


def board_errors(X, Y, T_bf, det, corners, ids, K, D):
    corners = order_like_model(X, Y, T_bf, det, corners, ids, K, D)
    T = X @ T_bf @ Y
    rv, tv = se3.to_rvec_tvec(T)
    obj = det.object_points(ids)
    pr, _ = cv2.projectPoints(obj, rv, tv, K, D)
    px = np.linalg.norm(pr.reshape(-1, 2) - corners, axis=1)
    r = det.pose(corners, ids, K, D)
    c = det.spec.centre_m
    centre = None
    if r["ok"]:
        centre = float(np.linalg.norm((T @ np.r_[c, 1])[:3] - (r["T_cam_board"] @ np.r_[c, 1])[:3]) * 1000)
    return float(np.sqrt(np.mean(px ** 2))), centre, pr.reshape(-1, 2)


def overlay(img, X, Y, chain, q, det, K, D, corners=None, ids=None):
    vis = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    links = chain.links(q)
    pts = np.array([(X @ links[ln])[:3, 3] for ln in SKELETON])
    uv, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), K, D)
    uv = uv.reshape(-1, 2).astype(int)
    for a_, b_ in zip(uv[:-1], uv[1:]):
        cv2.line(vis, tuple(a_), tuple(b_), (0, 220, 255), 3)
    for p in uv:
        cv2.circle(vis, tuple(p), 6, (0, 220, 255), -1)
    T = X @ links["lbr_link_ee"] @ Y
    rv, tv = se3.to_rvec_tvec(T)
    allc, _ = cv2.projectPoints(det.obj_all, rv, tv, K, D)
    for p in allc.reshape(-1, 2):
        cv2.drawMarker(vis, (int(p[0]), int(p[1])), (0, 0, 255), cv2.MARKER_CROSS, 12, 2)
    if corners is not None:
        for p in corners:
            cv2.circle(vis, (int(round(p[0])), int(round(p[1]))), 7, (0, 255, 0), 2)
    return vis


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calib", default=str(ROOT / "config" / "handeye_current.json"))
    ap.add_argument("--move", action="store_true")
    ap.add_argument("--no-visibility", action="store_true",
                    help="do not skip poses where the arm would hide the board from the camera")
    ap.add_argument("--yes", action="store_true", help="T1: do not ask before moving (ignored in AUT)")
    ap.add_argument("--aut", action="store_true",
                    help="allow motion in AUT (no enabling switch): asks for y and counts down 3 s every time")
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--seconds", type=float, default=0, help="live mode: stop after this many seconds (0 = until q)")
    ap.add_argument("--vmax-joint", type=float, default=0.2)
    ap.add_argument("--vmax-point", type=float, default=0.15)
    a = ap.parse_args()
    cal = json.loads(Path(a.calib).read_text())
    spec = BoardSpec(**cal["board"])
    det = Detector(spec)
    K, D = np.array(cal["K"], float), np.array(cal["D"], float)
    X = se3.inv(T_from(cal["T_base_color_optical"]))
    Y = T_from(cal["T_flange_board"])
    chain = Chain.load()
    ros = Ros("calib_handeye_verify")
    cam, robot = CameraLink(ros), RobotLink(ros)
    t_end = time.monotonic() + 60
    while time.monotonic() < t_end and (not cam.color or not robot.fresh()):
        time.sleep(0.1)
    if not cam.color or not robot.fresh():
        ros.close()
        sys.exit("need camera frames and /lbr/joint_states (camera.sh, driver, LBRServer; T1: enabling + Start)")
    out = RESULTS / time.strftime("verify_%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=False)
    if not a.move:
        t0, last_print, errs, vis = time.monotonic(), 0.0, [], None
        try:
            while not a.seconds or time.monotonic() - t0 < a.seconds:
                st, img = cam.latest()
                q, _ = robot.joint_state()
                if img is None or q is None:
                    time.sleep(0.02)
                    continue
                c, ids, _ = det.detect(img)
                if len(ids) >= 6:
                    rms, centre, _ = board_errors(X, Y, chain.fk(q), det, c, ids, K, D)
                    errs.append((rms, centre))
                if not a.no_window:
                    vis = overlay(img, X, Y, chain, q, det, K, D, c if len(ids) else None)
                    if errs:
                        cv2.putText(vis, f"board: {errs[-1][0]:.2f} px, centre {errs[-1][1] or float('nan'):.1f} mm",
                                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
                    cv2.imshow("hand-eye check", vis)
                    if (cv2.waitKey(1) & 0xFF) == ord("q"):
                        break
                if time.monotonic() - last_print > 2.0 and errs:
                    last_print = time.monotonic()
                    print(f"board: model vs image {errs[-1][0]:.2f} px, centre {errs[-1][1] or float('nan'):.1f} mm")
                time.sleep(0.03)
        except KeyboardInterrupt:
            pass
        if vis is not None:
            cv2.imwrite(str(out / "overlay_last.jpg"), vis)
        if not a.no_window:
            cv2.destroyAllWindows()
        ros.close()
        if errs:
            e = np.array([(r, c if c is not None else np.nan) for r, c in errs])
            print(f"live check: {len(e)} frames, median {np.nanmedian(e[:, 0]):.2f} px, board centre median "
                  f"{np.nanmedian(e[:, 1]):.1f} mm")
            (out / "live.json").write_text(json.dumps(dict(calib=a.calib, frames=len(e),
                                                           median_px=float(np.nanmedian(e[:, 0])),
                                                           median_centre_mm=float(np.nanmedian(e[:, 1])))))
        return
    # ---------------------------------------------------------------- held-out poses
    if not robot.wait_ready(30, need_fri=True):
        ros.close()
        sys.exit("robot not in COMMANDING_ACTIVE")
    try:
        mode = check_mode(robot, allow_aut=a.aut)
    except SystemExit:                     # AUT without --aut: stop the ROS thread first, else the exit
        ros.close()                        # prints 'terminate called without an active exception'
        raise
    q0, _ = robot.joint_state()
    visible = None if a.no_visibility else Visibility.from_calibration(chain, cal).check
    poses, rejected = plan_poses(chain, q0, pose_set=VERIFY_SET, visible=visible)
    poses = poses[1:] + [poses[0]]          # test poses first, start pose last
    for r in rejected:
        print(f"  skipped {r['label']}: {r['reason']}")
    print(f"{len(poses)} verification poses ({len(rejected)} rejected); {hold_hint(mode)}")
    if not confirm(mode, a.yes, "start the motion?"):
        ros.close()
        return
    robot.start()
    rows = []
    try:
        for p in poses:
            T = move_duration(chain, robot.hold_q, p["q"], a.vmax_joint, a.vmax_point)
            ok, msg = robot.move_to(p["q"], T, settle=1.0)
            if not ok:
                print("STOPPED:", msg)
                break
            res, why = capture(cam, robot, det, K, D, 5)
            if res is None:
                print(f"  {p['label']}: skipped ({why})")
                continue
            rms, centre, _ = board_errors(X, Y, chain.fk(res["q_meas"]), det, res["corners"], res["ids"], K, D)
            rows.append(dict(label=p["label"], rms_px=rms, centre_mm=centre, distance_m=res["pose"]["distance_m"]))
            print(f"  {p['label']:52s} model vs image {rms:.2f} px, board centre {centre:.2f} mm")
            vis = overlay(res["image"], X, Y, chain, res["q_meas"], det, K, D, res["corners"])
            cv2.imwrite(str(out / f"verify_{len(rows):02d}.jpg"), vis)
        T = move_duration(chain, robot.hold_q, q0, a.vmax_joint, a.vmax_point)
        robot.move_to(q0, T, settle=0.3)
    except KeyboardInterrupt:
        print("Ctrl-C")
    finally:
        robot.stop()
        ros.close()
    if rows:
        c = np.array([r["centre_mm"] for r in rows if r["centre_mm"] is not None])
        px = np.array([r["rms_px"] for r in rows])
        verdict = "GOOD" if np.median(c) <= 3.0 and c.max() <= 6.0 and np.median(px) <= 1.5 else "CHECK"
        summary = dict(calib=a.calib, rows=rows, median_centre_mm=float(np.median(c)), max_centre_mm=float(c.max()),
                       median_px=float(np.median(px)), verdict=verdict)
        (out / "verify.json").write_text(json.dumps(summary, indent=1))
        print(f"held-out: board centre median {np.median(c):.2f} mm, max {c.max():.2f} mm; "
              f"{np.median(px):.2f} px -> {verdict}\nsaved {out}")


if __name__ == "__main__":
    main()
