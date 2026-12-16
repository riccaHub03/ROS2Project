"""Shared capture helpers for the hand-eye scripts."""
from __future__ import annotations

import time

import numpy as np

from .board import BoardSpec


def load_board(path, square_mm):
    spec = BoardSpec.load(path)
    if square_mm:
        ratio = square_mm / 1000 / spec.square_m
        spec.square_m *= ratio
        spec.marker_m *= ratio
    return spec


def capture(cam, robot, det, K, D, n_frames, min_frac=0.6, max_pnp_rms_px=1.0, max_jitter_px=1.0):
    """Average the board corners over n frames received from now on. -> dict or None (+ reason).
    A sharp, fully visible board gives a PnP rms and a corner jitter of 0.05-0.3 px. On 2026-12-03 a pose with the
    forearm in front of part of the board gave 17.5 px and 125 px (corners on the wrong squares, changing between
    frames); such captures are refused instead of being saved as samples."""
    t0 = time.monotonic()
    frames, depth = cam.frames_after(t0, n_frames, timeout=5.0)
    t1 = time.monotonic()
    if frames is None:
        return None, "no camera frames"
    dets = [det.detect(img) for _, img in frames]
    ids_sets = [set(d[1].tolist()) for d in dets if len(d[1])]
    if len(ids_sets) < max(2, n_frames // 2):
        return None, "board not detected"
    common = sorted(set.intersection(*ids_sets))
    if len(common) < np.ceil(det.spec.n_corners * min_frac):
        return None, f"only {len(common)}/{det.spec.n_corners} corners in every frame"
    stack = []
    for c, ids, _ in dets:
        if not len(ids):
            continue
        pos = {i: k for k, i in enumerate(ids)}
        if all(i in pos for i in common):
            stack.append(np.array([c[pos[i]] for i in common]))
    corners = np.mean(stack, axis=0)
    jitter = float(np.max(np.std(stack, axis=0))) if len(stack) > 1 else 0.0
    ids = np.array(common)
    r = det.pose(corners, ids, K, D)
    if not r["ok"]:
        return None, r.get("reason", "pose failed")
    if r["rms_px"] > max_pnp_rms_px or jitter > max_jitter_px:
        return None, (f"corners do not fit a flat board (PnP rms {r['rms_px']:.1f} px, jitter {jitter:.1f} px): "
                      f"part of the board is probably hidden by the arm, or a reflection")
    q = robot.mean_q(t0 - 0.05, t1)
    return dict(corners=corners, ids=ids, pose=r, q_meas=q, image=frames[-1][1], depth=depth,
                stamp=frames[-1][0], n_frames=len(stack), jitter_px=jitter), "ok"
