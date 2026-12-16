#!/usr/bin/env python3
"""End-to-end synthetic check of the eye-to-hand pipeline with known truth.
Camera where the sorting simulation mounts it (opposite table edge, looking down at the robot), A4 board on the
flange, rendered D456-like images, nominal iiwa7 model for the solver while the 'true' robot has small link errors.
Usage: python3 tests/synthetic_handeye.py OUT_DIR [--board config/board_A4_4x6_45mm.json] [--seed 1]"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calib import handeye, se3  # noqa: E402
from calib.board import BoardSpec, Detector  # noqa: E402
from calib.kin import Chain  # noqa: E402
from calib.plan import plan_poses  # noqa: E402
from calib.render import SynthCamera  # noqa: E402

# sorting simulation (world_carry_or_towel_v1): camera eye and target in the world, robot base in the world
CAM_EYE_W, CAM_TARGET_W, BASE_W = np.array([1.25, -0.05, 1.10]), np.array([0.70, 0.0, 0.20]), np.array([0.02, -0.10, 0.202])


def optical_look_at(eye, target, up=(0, 0, 1)):
    z = target - eye
    z /= np.linalg.norm(z)
    y = -(np.asarray(up, float) - z * (z @ up))
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    return se3.make_T(np.column_stack([x, y, z]), eye)


def perturbed_chain(chain: Chain, rng, mm=0.3, deg=0.02) -> Chain:
    import copy
    c = copy.deepcopy(chain)
    for j in c.joints:
        dR = se3.rotvec_to_R(rng.normal(0, np.radians(deg), 3))
        j.T_origin = j.T_origin @ se3.make_T(dR, rng.normal(0, mm / 1000, 3))
    return c


def start_pose(chain: Chain, T_base_cam, work_base, flange_away: bool = False):
    """What the user does with the smartPAD: board held 25-40 cm above the work area, face toward the camera.
    flange_away: the printed side faces the arm (the lab plate, 2026-11-24), so the flange points away from the camera."""
    cam = T_base_cam[:3, 3]
    for back in (0.12, 0.08, 0.16, 0.04):
        for h in (0.30, 0.35, 0.25, 0.40):
            p = work_base + np.array([-back, 0.0, h])
            z = cam - p
            z /= np.linalg.norm(z)
            if flange_away:
                z = -z
            x = np.cross([0, 0, 1.0], z)
            x /= np.linalg.norm(x)
            F = se3.make_T(np.column_stack([x, np.cross(z, x), z]), p)
            for seed in ([0, 0.5, 0, -1.3, 0, 0.6, 0], [0, 0.8, 0, -0.9, 0, -0.6, 0], [0, 0.3, 0, -1.6, 0, 1.0, 0],
                         [0, -0.3, 0, -1.8, 0, -1.0, 0], [0, 0.6, 0, -1.2, 0, 1.4, 0], [0, 0.4, 0, -1.0, 0, 1.6, 0]):
                q, ok, pe, re = chain.ik(F, seed, margin_rad=np.radians(15))
                if ok:
                    return q, p
    raise RuntimeError("no start pose")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--board", default=str(ROOT / "config" / "board_A4_4x6_45mm.json"))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--kin-mm", type=float, default=0.3)
    ap.add_argument("--kin-deg", type=float, default=0.02)
    ap.add_argument("--joint-noise", type=float, default=1e-4)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    spec = BoardSpec.load(a.board)
    chain = Chain.load()
    true_chain = perturbed_chain(chain, rng, a.kin_mm, a.kin_deg)
    T_base_cam_true = optical_look_at(CAM_EYE_W - BASE_W, CAM_TARGET_W - BASE_W)
    X_true = se3.inv(T_base_cam_true)
    # board on the flange: printed face along flange +z (board z points into the board), centre offset, spun 30 deg
    R_fb = se3.rot_x(np.pi) @ se3.rot_z(np.radians(30))
    centre_f = np.array([0.015, -0.01, 0.012])
    Y_true = se3.make_T(R_fb, centre_f - R_fb @ spec.centre_m)

    q0, p0 = start_pose(chain, T_base_cam_true, CAM_TARGET_W - BASE_W)
    print(f"start pose: flange at {np.round(p0, 3)} m in the base, q0 {np.round(q0, 2)}")
    poses, rejected = plan_poses(chain, q0)
    cam, det = SynthCamera(spec), Detector(spec)
    samples, log = [], []
    for k, p in enumerate(poses):
        q_true = p["q"]
        q_meas = q_true + rng.normal(0, a.joint_noise, 7)
        T_cb_true = X_true @ true_chain.fk(q_true) @ Y_true
        img = cam.render(T_cb_true, rng=rng)
        c, ids, _ = det.detect(img)
        r = det.pose(c, ids, cam.K, cam.D)
        log.append(dict(k=k, label=p["label"], corners=int(len(ids)), ok=bool(r["ok"]),
                        distance_m=r.get("distance_m"), view_deg=r.get("view_angle_deg")))
        if r["ok"]:
            samples.append(dict(T_base_flange=chain.fk(q_meas), T_cam_board=r["T_cam_board"],
                                obj=det.object_points(ids), img=c))
    rep = handeye.solve(samples, cam.K, cam.D, spec.centre_m)
    loo_rms, loo_cen, loo_shift = handeye.leave_one_out(samples, cam.K, cam.D, rep["X"], rep["Y"], spec.centre_m)
    e_t, e_r = se3.pose_error(rep["T_base_cam"], T_base_cam_true)
    # what matters for sorting: error of table points (work area 0.4 x 0.4 m around the camera target) in the base
    g = np.linspace(-0.2, 0.2, 5)
    pts_base = np.array([[x, y, 0.0] for x in g for y in g]) + (CAM_TARGET_W - BASE_W)
    pts_cam = (X_true @ np.c_[pts_base, np.ones(len(pts_base))].T)[:3]
    back = (rep["T_base_cam"] @ np.r_[pts_cam, np.ones((1, pts_cam.shape[1]))])[:3].T
    work_err = np.linalg.norm(back - pts_base, axis=1) * 1000
    starts = {k: (v.get("rms_px"), (se3.pose_error(v["T_base_cam"], T_base_cam_true) if "X" in v else None))
              for k, v in rep["starts"].items()}
    result = dict(
        board=a.board, seed=a.seed, kin_error=dict(mm=a.kin_mm, deg=a.kin_deg), joint_noise_rad=a.joint_noise,
        planned=len(poses), rejected=rejected, detected=len(samples), log=log,
        camera_error_mm=e_t * 1000, camera_error_deg=e_r, work_area_error_mm=dict(max=float(work_err.max()),
                                                                                 mean=float(work_err.mean())),
        refine_rms_px=rep["refine"]["rms_px"], cam_pos_sigma_mm=rep["refine"]["cam_pos_sigma_mm"],
        cam_rot_sigma_deg=rep["refine"]["cam_rot_sigma_deg"], best_start=rep["best_start"],
        classic=dict((k, dict(rms_px=v[0], err_mm=None if v[1] is None else v[1][0] * 1000,
                              err_deg=None if v[1] is None else v[1][1])) for k, v in starts.items()),
        loo=dict(rms_px_median=float(np.median(loo_rms)), rms_px_max=float(loo_rms.max()),
                 centre_err_mm_median=float(np.median(loo_cen)), centre_err_mm_max=float(loo_cen.max()),
                 camera_shift_mm_max=float(loo_shift.max())),
        Y_error=dict(zip(("mm", "deg"), np.array(se3.pose_error(rep["Y"], Y_true)) * [1000, 1])),
    )
    (out / "synthetic_handeye.json").write_text(json.dumps(result, indent=1, default=float))
    print(f"poses planned {len(poses)} (rejected {len(rejected)}), detected {len(samples)}")
    for k, v in result["classic"].items():
        print(f"  {k:10s} rms {v['rms_px'] if v['rms_px'] is None else round(v['rms_px'], 3)} px, "
              f"camera err {v['err_mm'] if v['err_mm'] is None else round(v['err_mm'], 2)} mm "
              f"{v['err_deg'] if v['err_deg'] is None else round(v['err_deg'], 3)} deg")
    print(f"refined: rms {result['refine_rms_px']:.3f} px; camera error {result['camera_error_mm']:.2f} mm "
          f"{result['camera_error_deg']:.3f} deg; sigma {np.round(result['cam_pos_sigma_mm'], 2)} mm "
          f"{result['cam_rot_sigma_deg']:.3f} deg")
    print(f"work-area points: max {work_err.max():.2f} mm, mean {work_err.mean():.2f} mm")
    print(f"leave-one-out: rms median {result['loo']['rms_px_median']:.3f} px max {result['loo']['rms_px_max']:.3f}; "
          f"board centre median {result['loo']['centre_err_mm_median']:.2f} mm max {result['loo']['centre_err_mm_max']:.2f}")
    print(f"board on flange error: {result['Y_error']['mm']:.2f} mm {result['Y_error']['deg']:.3f} deg")
    return result


if __name__ == "__main__":
    main()
