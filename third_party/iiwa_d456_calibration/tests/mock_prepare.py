#!/usr/bin/env python3
"""Mock rehearsal helper.
  python3 tests/mock_prepare.py truth OUT_DIR      # write OUT_DIR/truth.json (camera pose, board mount, start pose)
  python3 tests/mock_prepare.py goto OUT_DIR       # move the mock robot to the start pose (what the smartPAD jog does)
  python3 tests/mock_prepare.py compare OUT_DIR SOLVE_DIR/handeye.json"""
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calib import se3  # noqa: E402
from calib.board import BoardSpec  # noqa: E402
from calib.kin import Chain  # noqa: E402
from tests.synthetic_handeye import BASE_W, CAM_EYE_W, CAM_TARGET_W, optical_look_at, start_pose  # noqa: E402


def truth(out):
    spec = BoardSpec.load(os.environ.get("MOCK_BOARD", ROOT / "config" / "board_A4_4x6_45mm.json"))
    chain = Chain.load()
    T_base_cam = optical_look_at(CAM_EYE_W - BASE_W, CAM_TARGET_W - BASE_W)
    arm = os.environ.get("MOCK_MOUNT", "out") == "arm"
    if arm:
        # like the lab plate (2026-11-24 photos): flat on the flange face, printed side towards the arm (board z =
        # flange z), centre ~10 cm off the flange axis, 6 mm in front of the face
        R_fb = se3.rot_z(np.radians(30))
        Y = se3.make_T(R_fb, np.array([0.07, 0.07, 0.006]) - R_fb @ spec.centre_m)
    else:
        R_fb = se3.rot_x(np.pi) @ se3.rot_z(np.radians(30))
        Y = se3.make_T(R_fb, np.array([0.015, -0.01, 0.012]) - R_fb @ spec.centre_m)
    q0, _ = start_pose(chain, T_base_cam, CAM_TARGET_W - BASE_W, flange_away=arm)
    # realsense2_camera's camera_link -> colour optical: optical axes (z fwd, x right, y down) and a 59 mm offset
    T_cl = se3.make_T(np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float), [0.0, 0.059, 0.0])
    d = dict(board=spec.__dict__, X=se3.inv(T_base_cam).tolist(), Y=Y.tolist(), q0=q0.tolist(),
             T_camera_link_color_optical=T_cl.tolist(), kin_mm=0.3, kin_deg=0.02, kin_seed=5, depth_bias_m=0.004)
    Path(out).mkdir(parents=True, exist_ok=True)
    (Path(out) / "truth.json").write_text(json.dumps(d, indent=1))
    print("truth written")


def goto(out):
    from calib.rosio import RobotLink, Ros
    t = json.loads((Path(out) / "truth.json").read_text())
    ros = Ros("mock_goto")
    robot = RobotLink(ros)
    if not robot.wait_ready(30, need_fri=False):
        sys.exit("no mock joint states")
    robot.start()
    q, _ = robot.joint_state()
    dur = max(2.0, np.max(np.abs(np.array(t["q0"]) - q)) / 0.5 * np.pi / 2)
    ok, msg = robot.move_to(t["q0"], dur, settle=0.5)
    robot.stop()
    ros.close()
    print("goto start:", ok, msg)
    if not ok:
        sys.exit(1)


def compare(out, solve_json):
    t = json.loads((Path(out) / "truth.json").read_text())
    s = json.loads(Path(solve_json).read_text())
    T_true = se3.inv(np.array(t["X"]))
    T_est = np.array(s["T_base_color_optical"]["matrix"])
    e_t, e_r = se3.pose_error(T_est, T_true)
    T_cl = np.array(t["T_camera_link_color_optical"])
    e_link = None
    if s.get("T_base_camera_link"):
        e_link = se3.pose_error(np.array(s["T_base_camera_link"]["matrix"]), T_true @ se3.inv(T_cl))
    g = np.linspace(-0.2, 0.2, 5)
    pts = np.array([[x, y, 0.0] for x in g for y in g]) + (CAM_TARGET_W - BASE_W)
    pc = (se3.inv(T_true) @ np.c_[pts, np.ones(len(pts))].T)
    back = (T_est @ pc)[:3].T
    w = np.linalg.norm(back - pts, axis=1) * 1000
    res = dict(camera_error_mm=e_t * 1000, camera_error_deg=e_r,
               camera_link_error_mm=None if e_link is None else e_link[0] * 1000,
               work_area_error_mm_mean=float(w.mean()), work_area_error_mm_max=float(w.max()),
               depth_bias_true_mm=t["depth_bias_m"] * 1000,
               depth_bias_reported_mm=(s["metrics"].get("depth_on_board") or {}).get("bias_mm_median"),
               verdict=s["verdict"])
    (Path(out) / "compare.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    cmd, out = sys.argv[1], sys.argv[2]
    {"truth": lambda: truth(out), "goto": lambda: goto(out),
     "compare": lambda: compare(out, sys.argv[3])}[cmd]()
