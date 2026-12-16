#!/usr/bin/env python3
"""Step 3: eye-to-hand data collection on the iiwa 7 (camera fixed, board on the flange).

Before: scripts/camera.sh running; lbr-stack driver running (hardware.launch.py with
lbr_joint_position_command_controller); the robot jogged with the smartPAD to a START POSE where the board faces the
camera 25-40 cm above the table; LBRServer started; T1: enabling switch + Start held. AUT: add --aut.
The script checks that the board is visible, plans about 16 poses around the start pose (tilts of 15-20 deg, spins of
45 deg, shifts of 4-8 cm; joint-limit margin 8 deg; never more than 8 cm below the start), shows the plan, asks
for 'y', and then moves slowly (<= 0.2 rad/s per joint, <= 0.15 m/s at elbow, wrist and flange), stops at each pose,
waits 1 s and averages the board corners over 5 frames. At the end it returns to the start pose.
If the motion stops (enabling switch released in T1; STOP key, q or Ctrl-C in AUT), restart the driver +
LBRServer and run with --resume DIR.

  python3 scripts/handeye_collect.py                  # plan, confirm, collect -> results/handeye_<time>/
  python3 scripts/handeye_collect.py --dry-run        # only plan from the current robot pose (no motion)
  python3 scripts/handeye_collect.py --resume results/handeye_<time>
  python3 scripts/handeye_collect.py --aut          # robot in AUT: asks for y, counts down 3 s
Next: python3 scripts/handeye_solve.py results/handeye_<time>"""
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
from calib.kin import Chain  # noqa: E402
from calib.plan import move_duration, plan_poses  # noqa: E402
from calib.capture import capture, load_board  # noqa: E402
from calib.rosio import CameraLink, RobotLink, Ros  # noqa: E402
from calib.safety import check_mode, confirm, hold_hint, restart_hint  # noqa: E402
from calib.visibility import Visibility  # noqa: E402

DEFAULT_BOARD = ROOT / "config" / "board_A4_4x6_45mm.json"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default=str(DEFAULT_BOARD))
    ap.add_argument("--square-mm", type=float, default=None, help="measured printed square size (mm)")
    ap.add_argument("--intrinsics", default=None, help="intrinsics_own.json from intrinsics_check (default: factory)")
    ap.add_argument("--resume", default=None)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--visibility-calib", default=str(ROOT / "config" / "handeye_current.json"),
                    help="earlier calibration used to skip poses where the arm would hide the board "
                         "('none' = no check; the check is also skipped when the file does not exist)")
    ap.add_argument("--yes", action="store_true", help="T1: do not ask before moving (ignored in AUT)")
    ap.add_argument("--aut", action="store_true",
                    help="allow motion in AUT (no enabling switch): asks for y and counts down 3 s every time")
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--vmax-joint", type=float, default=0.2)
    ap.add_argument("--vmax-point", type=float, default=0.15)
    ap.add_argument("--settle", type=float, default=1.0)
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--pivot", type=float, nargs=3, default=[0.0, 0.0, 0.05],
                    help="point on the flange axis the tilts turn about (m, flange frame)")
    ap.add_argument("--wait", type=float, default=120.0, help="seconds to wait for the robot / camera")
    a = ap.parse_args()

    chain = Chain.load()
    if a.resume:
        out = Path(a.resume)
        plan_doc = json.loads((out / "plan.json").read_text())
        spec = BoardSpec(**plan_doc["board"])
    else:
        out = RESULTS / time.strftime("handeye_%Y%m%d_%H%M%S")
        spec = load_board(a.board, a.square_mm)
        plan_doc = None
    det = Detector(spec)
    if plan_doc is not None and plan_doc.get("chessboard_reference_dir") is not None:
        det.reference_dir = np.array(plan_doc["chessboard_reference_dir"], float)

    ros = Ros("calib_handeye_collect")
    cam = CameraLink(ros)
    robot = RobotLink(ros)
    print("waiting for the camera ...")
    t_end = time.monotonic() + a.wait
    while time.monotonic() < t_end and (cam.info is None or not cam.color):
        time.sleep(0.1)
    if cam.info is None:
        ros.close()
        sys.exit("no camera: start scripts/camera.sh (and source env.sh in every terminal)")
    K, D = cam.K_D()
    intr_src = "factory camera_info"
    if a.intrinsics:
        j = json.loads(Path(a.intrinsics).read_text())
        K, D = np.array(j["K"], float), np.array(j["D"], float)
        intr_src = str(a.intrinsics)
    elif plan_doc is not None:            # resume: keep the intrinsics the collection started with
        K, D, intr_src = np.array(plan_doc["K"], float), np.array(plan_doc["D"], float), plan_doc.get("intrinsics", "plan")
    print("waiting for the robot (driver running, LBRServer started; T1: enabling switch + Start held) ...")
    if not robot.wait_ready(a.wait, need_fri=True):
        ros.close()
        sys.exit("robot not ready: no /lbr/joint_states or FRI session not COMMANDING_ACTIVE")
    try:
        mode = check_mode(robot, allow_aut=a.aut or a.dry_run)
    except SystemExit:                     # AUT without --aut: stop the ROS thread first, else the exit
        ros.close()                        # prints 'terminate called without an active exception'
        raise
    time.sleep(0.3)
    q_now, _ = robot.joint_state()

    if plan_doc is None:
        res, why = capture(cam, robot, det, K, D, a.frames)
        if res is None:
            ros.close()
            sys.exit(f"board not usable at the start pose ({why}). Jog the robot so the whole board faces the "
                     f"camera (board_view.py shows when it does) and run again.")
        if spec.kind == "chessboard":        # fixes the board's in-plane direction for an even number of squares
            det.set_reference(res["corners"])
        print(f"start pose: board {res['pose']['distance_m']:.2f} m from the camera, {len(res['ids'])} corners, "
              f"viewing angle {res['pose']['view_angle_deg']:.0f} deg")
        q0 = q_now
        visible = None
        vc = Path(a.visibility_calib) if a.visibility_calib != "none" else None
        if vc is not None and vc.exists():
            cal = json.loads(vc.read_text())
            T_base_cam = np.array(cal["T_base_color_optical"]["matrix"], float)
            T_cb_now = np.asarray(res["pose"]["T_cam_board"], float)
            # does the earlier calibration still describe this cell? It must predict the board seen at the start pose
            T_cb_pred = se3.inv(T_base_cam) @ chain.fk(q0) @ np.array(cal["T_flange_board"]["matrix"], float)
            d_m, d_deg = se3.pose_error(T_cb_pred, T_cb_now)
            if d_m > 0.03 or d_deg > 5.0:
                print(f"{vc} does not match this view (the board is {d_m * 100:.1f} cm, {d_deg:.0f} deg from where it "
                      f"predicts it: the camera or the board has moved): poses are not checked for the arm hiding the board")
            else:
                # the board's pose on the flange as mounted now: from this detection and the earlier camera pose
                Y = se3.inv(chain.fk(q0)) @ T_base_cam @ T_cb_now
                visible = Visibility(chain, T_base_cam, Y, spec, K, D, (cam.info.width, cam.info.height)).check
                v0 = visible(q0)
                print(f"line-of-sight check with {vc} (board {d_m * 1000:.0f} mm from its prediction): start pose "
                      f"clearance {v0['clearance_m'] * 100:+.1f} cm")
        else:
            print("no earlier calibration: poses are not checked for the arm hiding the board")
        poses, rejected = plan_poses(chain, q0, pivot_in_flange=tuple(a.pivot), visible=visible)
        for r in rejected:
            print(f"  skipped {r['label']}: {r['reason']}")
        plan_doc = dict(created=time.strftime("%Y-%m-%d %H:%M:%S"), board=spec.__dict__, q0=q0.tolist(),
                        pivot_in_flange=a.pivot, poses=[dict(q=p["q"].tolist(), label=p["label"]) for p in poses],
                        rejected=rejected, K=K.tolist(), D=D.tolist(), intrinsics=intr_src,
                        image_size=[cam.info.width, cam.info.height], camera_frame=cam.info.header.frame_id,
                        T_camera_link_color_optical=(None if cam.camera_link_from_color() is None
                                                     else cam.camera_link_from_color().tolist()),
                        limits=dict(vmax_joint=a.vmax_joint, vmax_point=a.vmax_point, settle=a.settle),
                        chessboard_reference_dir=(None if det.reference_dir is None else det.reference_dir.tolist()),
                        urdf="config/iiwa7_lbr_stack.urdf (lbr_description iiwa7, mode hardware)")
    poses = [dict(q=np.array(p["q"]), label=p["label"]) for p in plan_doc["poses"]]
    q0 = np.array(plan_doc["q0"])
    done = set()
    if a.resume and (out / "samples.jsonl").exists():
        done = {json.loads(ln)["index"] for ln in (out / "samples.jsonl").read_text().splitlines() if ln.strip()}
    todo = [i for i in range(len(poses)) if i not in done]
    # timing table
    q_prev, total = q_now, 0.0
    print(f"\n{len(poses)} poses ({len(plan_doc['rejected'])} rejected by the planner), {len(todo)} to do:")
    for i in todo:
        T = move_duration(chain, q_prev, poses[i]["q"], a.vmax_joint, a.vmax_point)
        total += T + a.settle + 0.6
        print(f"  {i:2d}  {poses[i]['label']:52s} max joint change {np.max(np.abs(poses[i]['q'] - q_prev)):.2f} rad, "
              f"move {T:4.1f} s")
        q_prev = poses[i]["q"]
    total += move_duration(chain, q_prev, q0, a.vmax_joint, a.vmax_point)
    lowest = min(chain.fk(p["q"])[2, 3] for p in poses) - chain.fk(q0)[2, 3]
    print(f"about {total:.0f} s in total ({hold_hint(mode)}); "
          f"lowest flange height {lowest * 100:+.1f} cm relative to the start")
    if a.dry_run:
        ros.close()
        print("dry run: nothing moved")
        return
    out.mkdir(parents=True, exist_ok=True)
    if not (out / "plan.json").exists():
        (out / "plan.json").write_text(json.dumps(plan_doc, indent=1))
    if not confirm(mode, a.yes, "start the automatic motion?"):
        ros.close()
        print(f"not started; plan saved in {out}")
        return

    window = not a.no_window
    state = dict(text="", stop=False)

    def tick():
        if not window:
            return True
        now = time.monotonic()
        if now - state.get("last", 0) < 0.1:
            return True
        state["last"] = now
        st, img = cam.latest()
        if img is not None:
            vis = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            cv2.putText(vis, state["text"], (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
            cv2.putText(vis, "q = stop", (20, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow("hand-eye collection", vis)
            if (cv2.waitKey(1) & 0xFF) == ord("q"):
                state["stop"] = True
                return False
        return True

    robot.start()
    n_ok, failed, aborted = 0, [], None
    try:
        for i in todo:
            state["text"] = f"pose {i + 1}/{len(poses)}: moving"
            T = move_duration(chain, robot.hold_q, poses[i]["q"], a.vmax_joint, a.vmax_point)
            ok, msg = robot.move_to(poses[i]["q"], T, settle=a.settle, tick=tick)
            if not ok:
                aborted = msg
                break
            state["text"] = f"pose {i + 1}/{len(poses)}: capturing"
            tick()
            res, why = capture(cam, robot, det, K, D, a.frames)
            if res is None or res["q_meas"] is None:
                failed.append(dict(index=i, label=poses[i]["label"], reason=why if res is None else "no joint states"))
                print(f"  pose {i:2d}: skipped ({failed[-1]['reason']})")
                continue
            img_name, dep_name = f"pose_{i:02d}.png", f"pose_{i:02d}_depth.png"
            cv2.imwrite(str(out / img_name), cv2.cvtColor(res["image"], cv2.COLOR_RGB2BGR))
            if res["depth"] is not None:
                cv2.imwrite(str(out / dep_name), res["depth"])
            r = res["pose"]
            sample = dict(index=i, label=poses[i]["label"], q_target=poses[i]["q"].tolist(),
                          q_meas=res["q_meas"].tolist(), T_base_flange=chain.fk(res["q_meas"]).tolist(),
                          ids=res["ids"].tolist(), corners=res["corners"].tolist(), n_frames=res["n_frames"],
                          corner_jitter_px=res["jitter_px"], T_cam_board=r["T_cam_board"].tolist(),
                          pnp_rms_px=r["rms_px"], distance_m=r["distance_m"], view_angle_deg=r["view_angle_deg"],
                          image=img_name, depth=dep_name if res["depth"] is not None else None, stamp=res["stamp"],
                          move_message=msg)
            with open(out / "samples.jsonl", "a") as f:
                f.write(json.dumps(sample) + "\n")
            n_ok += 1
            print(f"  pose {i:2d}: {len(res['ids'])} corners, {r['distance_m']:.2f} m, view {r['view_angle_deg']:.0f} deg, "
                  f"PnP rms {r['rms_px']:.2f} px, jitter {res['jitter_px']:.2f} px" + ("" if msg == "ok" else f" ({msg})"))
            if window:
                vis = draw(res["image"], res["corners"], res["ids"], K, D, r["T_cam_board"])
                cv2.imshow("hand-eye collection", cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
                cv2.waitKey(1)
        if aborted is None:
            state["text"] = "returning to the start pose"
            T = move_duration(chain, robot.hold_q, q0, a.vmax_joint, a.vmax_point)
            ok, msg = robot.move_to(q0, T, settle=0.3, tick=tick)
            if not ok:
                aborted = f"while returning to the start: {msg}"
    except KeyboardInterrupt:
        aborted = "Ctrl-C"
    finally:
        robot.stop()
        if window:
            cv2.destroyAllWindows()
        with open(out / "collect_log.jsonl", "a") as f:
            f.write(json.dumps(dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), new_samples=n_ok, failed=failed,
                                    aborted=aborted)) + "\n")
        ros.close()
    total_ok = len(done) + n_ok
    print(f"\nsamples in {out}: {total_ok} of {len(poses)} poses")
    if aborted:
        print(f"STOPPED: {aborted}\nthe robot holds its last command. To continue: {restart_hint(mode)}, then\n"
              f"  python3 scripts/handeye_collect.py --resume {out}{' --aut' if a.aut else ''}")
    if total_ok >= 10:
        print(f"next: python3 scripts/handeye_solve.py {out}")
    else:
        print("fewer than 10 samples: continue with --resume, or choose a start pose where the board faces the camera better")


if __name__ == "__main__":
    main()
