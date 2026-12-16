"""Eye-to-hand calibration: camera fixed, board on the flange.

Unknowns: X = T_cam_base (robot base in the camera), Y = T_flange_board (board on the flange).
Model per sample i: T_cam_board_i = X @ T_base_flange_i @ Y.
Starts from OpenCV's classic solvers, then refines X and Y jointly on the board-corner pixels.
"""
from __future__ import annotations

import cv2
import numpy as np

from . import se3

HAND_EYE_METHODS = {
    "tsai": cv2.CALIB_HAND_EYE_TSAI,
    "park": cv2.CALIB_HAND_EYE_PARK,
    "horaud": cv2.CALIB_HAND_EYE_HORAUD,
    "andreff": cv2.CALIB_HAND_EYE_ANDREFF,
    "daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS,
}
RWHE_METHODS = {"shah": cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH, "li": cv2.CALIB_ROBOT_WORLD_HAND_EYE_LI}


def _average_Y(X, T_bf, T_cb):
    Ys = [se3.inv(Tbf) @ se3.inv(X) @ Tcb for Tbf, Tcb in zip(T_bf, T_cb)]
    return se3.make_T(se3.mean_rotation([Y[:3, :3] for Y in Ys]), np.mean([Y[:3, 3] for Y in Ys], axis=0))


def classic_solutions(T_base_flange, T_cam_board) -> dict:
    """-> {method: (X, Y)} from OpenCV calibrateHandEye (eye-to-hand form) and calibrateRobotWorldHandEye."""
    out = {}
    T_fb = [se3.inv(T) for T in T_base_flange]            # base expressed in the flange ("base2gripper")
    R_a = [T[:3, :3] for T in T_fb]
    t_a = [T[:3, 3].reshape(3, 1) for T in T_fb]
    R_b = [T[:3, :3] for T in T_cam_board]
    t_b = [T[:3, 3].reshape(3, 1) for T in T_cam_board]
    for name, flag in HAND_EYE_METHODS.items():
        try:
            R, t = cv2.calibrateHandEye(R_a, t_a, R_b, t_b, method=flag)   # -> camera in the base
            X = se3.inv(se3.make_T(R, t))
            out[name] = (X, _average_Y(X, T_base_flange, T_cam_board))
        except cv2.error as exc:
            out[name] = exc
    R_c = [T[:3, :3] for T in T_base_flange]
    t_c = [T[:3, 3].reshape(3, 1) for T in T_base_flange]
    for name, flag in RWHE_METHODS.items():
        try:
            # OpenCV's (world, cam, base, gripper) = our (board, cam, flange, base)
            R_bw, t_bw, R_gc, t_gc = cv2.calibrateRobotWorldHandEye(R_b, t_b, R_c, t_c, method=flag)
            X = se3.make_T(R_gc, t_gc)                        # gripper2cam = base in the camera
            Y = se3.inv(se3.make_T(R_bw, t_bw))              # base2world = flange in the board
            out[name] = (X, Y)
        except cv2.error as exc:
            out[name] = exc
    return out


def _pack(X, Y):
    return np.r_[se3.R_to_rotvec(X[:3, :3]), X[:3, 3], se3.R_to_rotvec(Y[:3, :3]), Y[:3, 3]]


def _unpack(p):
    return se3.from_rvec_tvec(p[0:3], p[3:6]), se3.from_rvec_tvec(p[6:9], p[9:12])


def reprojection(p, samples, K, D):
    """Stacked pixel residuals of all samples. samples: list of dict(T_base_flange, obj Nx3, img Nx2)."""
    X, Y = _unpack(p)
    res = []
    for s in samples:
        T = X @ s["T_base_flange"] @ Y
        r, t = se3.to_rvec_tvec(T)
        proj, _ = cv2.projectPoints(s["obj"], r, t, K, D)
        res.append((proj.reshape(-1, 2) - s["img"]).ravel())
    return np.concatenate(res)


def per_sample_rms(X, Y, samples, K, D):
    out = []
    for s in samples:
        T = X @ s["T_base_flange"] @ Y
        r, t = se3.to_rvec_tvec(T)
        proj, _ = cv2.projectPoints(s["obj"], r, t, K, D)
        out.append(float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - s["img"]) ** 2, axis=1)))))
    return np.array(out)


def refine(X0, Y0, samples, K, D, iters: int = 60, huber_px: float = 1.5):
    """Levenberg-Marquardt with Huber weights and a numerical Jacobian. -> dict(X, Y, rms_px, cov, ...)."""
    K, D = np.asarray(K, float), np.asarray(D, float).reshape(-1)
    p = _pack(X0, Y0)
    lam = 1e-3
    steps = np.r_[[1e-6] * 3, [1e-6] * 3, [1e-6] * 3, [1e-6] * 3]

    def weighted(p_):
        r = reprojection(p_, samples, K, D)
        a = np.abs(r)
        w = np.where(a <= huber_px, 1.0, huber_px / np.maximum(a, 1e-12))
        return r, np.sqrt(w)

    r, sw = weighted(p)
    cost = float(np.sum((sw * r) ** 2))
    for _ in range(iters):
        J = np.empty((r.size, p.size))
        for k in range(p.size):
            dp = np.zeros_like(p)
            dp[k] = steps[k]
            J[:, k] = (reprojection(p + dp, samples, K, D) - reprojection(p - dp, samples, K, D)) / (2 * steps[k])
        Jw, rw = J * sw[:, None], r * sw
        A, g = Jw.T @ Jw, Jw.T @ rw
        improved = False
        for _ in range(10):
            delta = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), g)
            r_new, sw_new = weighted(p + delta)
            c_new = float(np.sum((sw_new * r_new) ** 2))
            if c_new < cost:
                p, r, sw, cost = p + delta, r_new, sw_new, c_new
                lam = max(lam / 3, 1e-9)
                improved = True
                break
            lam *= 5
        if not improved or np.max(np.abs(delta)) < 1e-10:
            break
    X, Y = _unpack(p)
    n_res = r.size
    sigma2 = float(np.sum(r ** 2) / max(n_res - p.size, 1))
    try:
        cov = sigma2 * np.linalg.inv(J.T @ J)
    except np.linalg.LinAlgError:
        cov = np.full((p.size, p.size), np.nan)
    # 1-sigma of the camera position in the base frame (propagate through T_base_cam = X^-1) and its rotation
    T_bc = se3.inv(X)
    jac_c = np.zeros((3, 6))
    eps = 1e-7
    for k in range(6):
        dp = np.zeros(12)
        dp[k] = eps
        jac_c[:, k] = (se3.inv(_unpack(p + dp)[0])[:3, 3] - T_bc[:3, 3]) / eps
    cam_pos_cov = jac_c @ cov[:6, :6] @ jac_c.T
    return dict(X=X, Y=Y, rms_px=float(np.sqrt(np.mean(r.reshape(-1, 2) ** 2) * 2)), cov=cov,
                cam_pos_sigma_mm=(np.sqrt(np.clip(np.diag(cam_pos_cov), 0, None)) * 1000).tolist(),
                cam_rot_sigma_deg=float(np.degrees(np.sqrt(max(np.trace(cov[:3, :3]), 0)))))


def consistency(X, Y, T_base_flange, T_cam_board):
    """Per-sample disagreement between the model and each sample's own PnP pose (mm, deg)."""
    out = []
    for Tbf, Tcb in zip(T_base_flange, T_cam_board):
        pred = X @ Tbf @ Y
        out.append(se3.pose_error(pred, Tcb))
    return np.array(out).reshape(-1, 2) * np.array([1000.0, 1.0])


def board_centre_error_mm(X, Y, samples, centre_board):
    """Distance between predicted and PnP board centres (mm) per sample."""
    out = []
    for s in samples:
        pred = (X @ s["T_base_flange"] @ Y @ np.r_[centre_board, 1.0])[:3]
        meas = (s["T_cam_board"] @ np.r_[centre_board, 1.0])[:3]
        out.append(float(np.linalg.norm(pred - meas) * 1000))
    return np.array(out)


def solve(samples, K, D, centre_board=np.zeros(3)):
    """Full solve. samples: dicts with T_base_flange, T_cam_board, obj, img. -> report dict."""
    K, D = np.asarray(K, float), np.asarray(D, float).reshape(-1)
    T_bf = [s["T_base_flange"] for s in samples]
    T_cb = [s["T_cam_board"] for s in samples]
    classic = classic_solutions(T_bf, T_cb)
    starts = {}
    for name, sol in classic.items():
        if isinstance(sol, Exception):
            starts[name] = dict(error=str(sol))
            continue
        X, Y = sol
        rms = per_sample_rms(X, Y, samples, K, D)
        starts[name] = dict(X=X, Y=Y, rms_px=float(np.sqrt(np.mean(rms ** 2))),
                            T_base_cam=se3.inv(X))
    valid = {k: v for k, v in starts.items() if "X" in v and np.isfinite(v["rms_px"])}
    if not valid:
        raise RuntimeError("no classic solver produced a solution")
    best_start = min(valid, key=lambda k: valid[k]["rms_px"])
    ref = refine(valid[best_start]["X"], valid[best_start]["Y"], samples, K, D)
    X, Y = ref["X"], ref["Y"]
    cons = consistency(X, Y, T_bf, T_cb)
    centre_err = board_centre_error_mm(X, Y, samples, centre_board)
    spread_t = [se3.pose_error(se3.inv(v["X"]), se3.inv(X)) for v in valid.values()]
    return dict(X=X, Y=Y, T_base_cam=se3.inv(X), refine=ref, starts=starts, best_start=best_start,
                per_sample_rms_px=per_sample_rms(X, Y, samples, K, D), consistency=cons,
                centre_err_mm=centre_err,
                classic_spread=dict(max_mm=float(max(e[0] for e in spread_t) * 1000),
                                    max_deg=float(max(e[1] for e in spread_t))))


def leave_one_out(samples, K, D, X0, Y0, centre_board=np.zeros(3)):
    """Refit without sample i, predict sample i: -> arrays (rms_px, centre_err_mm, camera shift mm)."""
    rms, cen, shift = [], [], []
    T_bc_full = se3.inv(X0)
    for i in range(len(samples)):
        rest = samples[:i] + samples[i + 1:]
        r = refine(X0, Y0, rest, K, D, iters=25)
        rms.append(per_sample_rms(r["X"], r["Y"], [samples[i]], K, D)[0])
        cen.append(board_centre_error_mm(r["X"], r["Y"], [samples[i]], centre_board)[0])
        shift.append(np.linalg.norm(se3.inv(r["X"])[:3, 3] - T_bc_full[:3, 3]) * 1000)
    return np.array(rms), np.array(cen), np.array(shift)
