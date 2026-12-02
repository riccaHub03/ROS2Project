"""Check a mirror run (mirror_log.csv + driver_report.json) and export a compact trace for the slides.

    python3 analyze_mirror_log.py results/mirror_mock_YYYYMMDD_HHMMSS

Writes <run>/summary.json, <run>/mirror_check.png, and (latest run) results/mirror_mock_trace.json.
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np

JOINTS = [f"lbr_A{i}" for i in range(1, 8)]
V_MAX, A_MAX, BOX, TCP_MAX = 0.25, 0.5, 0.35, 0.2
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/medrob_lab_demos"))
from medrob_lab_demos.mirror_core import iiwa7_points  # noqa: E402


def main(run: Path) -> None:
    rows = list(csv.DictReader(open(run / "mirror_log.csv")))
    if len(rows) < 10:
        raise SystemExit("mirror_log.csv has too few rows")
    t = np.array([float(r["t"]) for r in rows])
    sim = np.array([[float(r[f"sim_{j}"]) for j in JOINTS] for r in rows])
    cmd = np.array([[float(r[f"cmd_{j}"]) for j in JOINTS] for r in rows])
    meas = np.array([[float(r[f"meas_{j}"]) for j in JOINTS] for r in rows])
    t = t - t[0]
    dt = np.diff(t)
    gaps = dt > 0.05                                     # separate armed segments (arm/disarm)
    ok = ~np.concatenate([[False], gaps])
    v = np.vstack([np.zeros(7), np.diff(cmd, axis=0) / np.maximum(dt, 1e-6)[:, None]])
    v[~ok] = 0.0
    nominal = float(np.median(dt))
    # Acceleration from the logged (measured) tick times: the filter steps with the measured period, so
    # v_k = dq_k / dt_k is the commanded velocity and (v_k - v_{k-1}) / dt_k its change.
    a = np.zeros_like(cmd)
    a[1:] = np.diff(v, axis=0) / np.maximum(dt, 1e-6)[:, None]
    seg_ok = ok.copy()
    seg_ok[1:] &= ok[:-1]
    a[:2] = 0.0
    a[~seg_ok] = 0.0
    report = json.loads((run / "driver_report.json").read_text()) if (run / "driver_report.json").exists() else {}
    q0 = np.array(report.get("q0", cmd[0]))
    # lag of the command behind the twin on the joint with the largest motion (cross-correlation of velocities)
    j = int(np.argmax(np.ptp(sim, axis=0)))
    vs, vc = np.gradient(sim[:, j], t), np.gradient(cmd[:, j], t)
    lags = np.arange(0, 120)
    corr = [np.dot(vs[: len(vs) - k], vc[k:]) for k in lags]
    lag_s = float(lags[int(np.argmax(corr))] * nominal)
    pts = np.array([iiwa7_points(q) for q in cmd])
    pt_speed = np.linalg.norm(np.diff(pts, axis=0), axis=2).max(axis=1) / np.maximum(dt, 1e-6)
    pt_speed = pt_speed[ok[1:]]
    summary = dict(
        ticks=len(t), duration_s=round(float(t[-1]), 2), command_period_ms=round(nominal * 1000, 2),
        tick_period_p1_p99_ms=[round(float(x) * 1000, 2) for x in np.percentile(dt[~gaps], [1, 99])],
        max_cmd_speed_rad_s=round(float(np.max(np.abs(v))), 4), limit_speed_rad_s=V_MAX,
        max_cmd_acc_rad_s2=round(float(np.percentile(np.abs(a), 99.9)), 3), limit_acc_rad_s2=A_MAX,
        max_point_speed_m_s=round(float(np.percentile(pt_speed, 99.9)), 4), limit_point_speed_m_s=TCP_MAX,
        tcp_limited_ticks=int(sum(int(r.get("tcp_limited", 0)) for r in rows)),
        max_offset_from_armed_pose_rad=round(float(np.max(np.abs(cmd - q0))), 4), box_rad=BOX,
        max_cmd_minus_measured_rad=round(float(np.max(np.abs(cmd - meas))), 5),
        lag_cmd_behind_sim_s=round(lag_s, 3), lag_joint=JOINTS[j],
        clamped_ticks=int(sum(int(r["clamped"]) for r in rows)),
        vel_limited_ticks=int(sum(int(r["vel_limited"]) for r in rows)),
        goals=[dict(name=g["name"], robot_minus_sim_final_rad=round(float(np.max(np.abs(
            np.array(g["robot_final"]) - np.array(g["sim_final"])))), 4), armed=g["armed"])
            for g in report.get("goals", [])],
    )
    summary["checks"] = dict(
        speed_within_limit=summary["max_cmd_speed_rad_s"] <= V_MAX * 1.005,   # log rounds to 1e-6
        acc_within_limit=summary["max_cmd_acc_rad_s2"] <= A_MAX * 1.05,
        point_speed_within_limit=summary["max_point_speed_m_s"] <= TCP_MAX * 1.02,
        box_respected=summary["max_offset_from_armed_pose_rad"] <= BOX + 1e-6,
        stayed_armed=all(g["armed"] for g in summary["goals"]) if summary["goals"] else None,
    )
    (run / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))

    # compact trace for the deck (10 Hz), joint A1 (it carries the clamp test)
    k = 0
    step = max(1, int(round(0.1 / nominal)))
    trace = dict(joint=JOINTS[k], t=[round(float(x), 2) for x in t[::step]],
                 sim=[round(float(x), 4) for x in sim[::step, k]], cmd=[round(float(x), 4) for x in cmd[::step, k]],
                 meas=[round(float(x), 4) for x in meas[::step, k]], box_upper=round(float(q0[k] + BOX), 4),
                 box_lower=round(float(q0[k] - BOX), 4), source="lbr-stack mock hardware (no robot), " + run.name,
                 summary=summary)
    (run.parent / "mirror_mock_trace.json").write_text(json.dumps(trace))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 8, "axes.spines.top": False,
                         "axes.spines.right": False, "axes.linewidth": 0.6})
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.6), dpi=200)
    ax[0].plot(t, sim[:, k], color="#4DBBD5", lw=1.4, label="twin (PyBullet)")
    ax[0].plot(t, cmd[:, k], color="#E64B35", lw=1.2, label="command")
    ax[0].plot(t, meas[:, k], color="#3C5488", lw=0.8, ls="--", label="measured (mock)")
    ax[0].axhline(q0[k] + BOX, color="#6E6E6E", lw=0.6, ls=":")
    ax[0].axhline(q0[k] - BOX, color="#6E6E6E", lw=0.6, ls=":")
    ax[0].set_xlabel("time (s)")
    ax[0].set_ylabel(f"{JOINTS[k]} (rad)")
    ax[0].legend(frameon=False, fontsize=7)
    ax[0].text(-0.15, 1.02, "a", transform=ax[0].transAxes, fontweight="bold", fontsize=10)
    for jj in range(7):
        ax[1].plot(t, np.abs(v[:, jj]), lw=0.8)
    ax[1].axhline(V_MAX, color="#E64B35", lw=0.8, ls="--")
    ax[1].set_xlabel("time (s)")
    ax[1].set_ylabel("|command velocity| (rad/s)")
    ax[1].text(-0.15, 1.02, "b", transform=ax[1].transAxes, fontweight="bold", fontsize=10)
    fig.tight_layout()
    fig.savefig(run / "mirror_check.png")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
