#!/usr/bin/env python3
"""Numbers for the 'why we calibrate' slides -> assets/why_calibrate.json.

Geometry: camera about 1.05 m from the work-area centre (the simulated mount, world_carry_or_towel_v1).
Simulation assumption: every sorting world samples a camera-pose error of 0.2 deg and 1.5 mm per axis (1 sigma),
key d435.extrinsic_error in the sorting project's oneshot/config/world_*.json; depth noise follows the D435 stereo
model there (848x480, vertical FOV 58 deg, 50 mm baseline, 0.08 px subpixel). Real D456: 95 mm baseline, depth
focal length about 426 px at 848x480.
"""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
Z_WORK = 1.05            # m, camera to the work-area centre
FX_COLOR = 644.0         # px, D456 colour at 1280x720
SIM_ROT_DEG, SIM_T_M = 0.2, 0.0015
SUBPIX = 0.08
F_D435_SIM = 240.0 / np.tan(np.radians(29.0))
F_D456, B_D456, B_D435 = 426.0, 0.095, 0.05


def work_area_points(rng, n):
    """Points of the work area in the camera frame: +-25 cm across, +-15 cm up, 0.9-1.2 m deep."""
    return np.stack([rng.uniform(-.25, .25, n), rng.uniform(-.15, .15, n), rng.uniform(.9, 1.2, n)], 1)


def point_error_mm(p, R, t):
    return np.linalg.norm(np.einsum('nij,nj->ni', R, p) + t - p, axis=1) * 1000.0


def main():
    rng = np.random.default_rng(0)
    n = 200_000
    p = work_area_points(rng, n)
    R = Rotation.from_rotvec(np.radians(rng.normal(0, SIM_ROT_DEG, (n, 3)))).as_matrix()
    t = rng.normal(0, SIM_T_M, (n, 3))
    e_sim = point_error_mm(p, R, t)
    R1 = np.broadcast_to(Rotation.from_rotvec(np.radians([1.0, 0, 0])).as_matrix(), (n, 3, 3))
    t1 = np.broadcast_to(np.array([0.01, 0, 0]), (n, 3))
    e_1deg = point_error_mm(p, R1, t1)
    sigma_z = lambda z, f, b: z * z * SUBPIX / (f * b) * 1000.0
    out = dict(
        z_work_m=Z_WORK,
        pixel_mm=Z_WORK / FX_COLOR * 1000.0,
        one_degree_mm=Z_WORK * np.tan(np.radians(1.0)) * 1000.0,
        sim_pose_error=dict(rot_deg_per_axis=SIM_ROT_DEG, trans_mm_per_axis=SIM_T_M * 1000,
                            work_area_mean_mm=float(e_sim.mean()), work_area_p95_mm=float(np.percentile(e_sim, 95))),
        example_1deg_10mm=dict(work_area_mean_mm=float(e_1deg.mean())),
        depth_sigma_mm={f'{z:.2f}': dict(d456=sigma_z(z, F_D456, B_D456), d435_sim=sigma_z(z, F_D435_SIM, B_D435))
                        for z in (1.05, 1.21)},
        depth_curve=dict(z_m=[round(z, 2) for z in np.arange(0.5, 1.51, 0.1)],
                         d456_mm=[round(sigma_z(z, F_D456, B_D456), 3) for z in np.arange(0.5, 1.51, 0.1)],
                         d435_sim_mm=[round(sigma_z(z, F_D435_SIM, B_D435), 3) for z in np.arange(0.5, 1.51, 0.1)]),
    )
    (HERE / 'assets' / 'why_calibrate.json').write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
