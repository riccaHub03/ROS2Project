#!/usr/bin/env python3
"""Delete the frames of a record_ros.py recording in which the robot stands still.

Kept: colour and depth frames and SAM3 masks from --lead seconds before the robot starts to move until --tail seconds
after it stops (the same window make_hover_video.py --active-only shows). The small text logs (joints.csv,
sam3/events.jsonl, record log) stay whole. The frame tables are rewritten to the kept rows; the full tables stay as
frames_*_full.csv, and recording.json gets a "trimmed" entry.

    python3 demo_hover/trim_recording.py <recording>/frames            # dry run: only counts
    python3 demo_hover/trim_recording.py <recording>/frames --do       # delete
"""
from __future__ import annotations

import argparse
import csv
import json
import time
from pathlib import Path

import numpy as np


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("frames")
    ap.add_argument("--lead", type=float, default=12.0)
    ap.add_argument("--tail", type=float, default=6.0)
    ap.add_argument("--speed-deg-s", type=float, default=0.5, help="a joint faster than this = the robot moves")
    ap.add_argument("--do", action="store_true")
    a = ap.parse_args()
    fr = Path(a.frames)
    if (fr / "frames_color_full.csv").exists():
        raise SystemExit("already trimmed (frames_color_full.csv exists)")

    rows = [r for r in csv.reader((fr / "joints.csv").open())][1:]
    rows = [r for r in rows if len(r) == 10]
    jt = np.array([float(r[1]) for r in rows])
    jq = np.degrees(np.array([[float(v) for v in r[3:10]] for r in rows]))
    k = 10
    speed = np.max(np.abs(jq[k:] - jq[:-k]), axis=1) / np.maximum(jt[k:] - jt[:-k], 1e-3)
    tm = (0.5 * (jt[k:] + jt[:-k]))[speed > a.speed_deg_s]
    if not len(tm):
        raise SystemExit("the robot never moved in this recording: nothing would be left, so nothing is deleted")

    def active(t: np.ndarray) -> np.ndarray:
        return np.searchsorted(tm, t + a.lead) > np.searchsorted(tm, t - a.tail)

    plan, kept_rows = [], {}
    for kind, ext in (("color", "jpg"), ("depth", "png")):
        table = list(csv.DictReader((fr / f"frames_{kind}.csv").open()))
        keep = active(np.array([float(r["wall_time"]) for r in table]))
        kept_rows[kind] = [r for r, kp in zip(table, keep) if kp]
        plan += [fr / f"{kind}_{int(r['index']):06d}.{ext}" for r, kp in zip(table, keep) if not kp]
        print(f"{kind}: keep {int(keep.sum())} of {len(table)}")
    # frames written after the table's last row (a writer still busy at the stop) have no time: not kept
    listed = {p.name for p in plan} | {f"{kd}_{int(r['index']):06d}.{ext}" for kd, ext in (("color", "jpg"), ("depth", "png"))
                                       for r in kept_rows[kd]}
    plan += [p for pat in ("color_*.jpg", "depth_*.png") for p in fr.glob(pat) if p.name not in listed]
    n_mask = k_mask = 0
    events = [json.loads(line) for line in (fr / "sam3" / "events.jsonl").open()]
    for e in events:
        if e["event"] != "mask":
            continue
        n_mask += 1
        t_frame = e["stamp_ns"] * 1e-9       # camera stamp = wall clock; the mask itself arrives ~0.5 s later
        if active(np.array([t_frame]))[0] or active(np.array([t_frame + 2.0]))[0]:
            k_mask += 1                      # the video shows a mask for up to 1.5 s after its frame
        else:
            plan.append(fr / "sam3" / f"mask_{e['index']:06d}.png")
    print(f"masks: keep {k_mask} of {n_mask}")
    plan = [p for p in plan if p.exists()]
    size = sum(p.stat().st_size for p in plan)
    spans = np.split(tm, np.flatnonzero(np.diff(tm) > 1.0) + 1)
    moving = [[time.strftime("%H:%M:%S", time.localtime(s[0])), time.strftime("%H:%M:%S", time.localtime(s[-1]))]
              for s in spans if s[-1] - s[0] > 0.3]
    print(f"robot moving: {moving}")
    print(f"{'DELETING' if a.do else 'dry run: would delete'} {len(plan)} files, {size / 1e9:.2f} GB")
    if not a.do:
        return
    for kind in ("color", "depth"):
        (fr / f"frames_{kind}.csv").rename(fr / f"frames_{kind}_full.csv")
        with (fr / f"frames_{kind}.csv").open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["index", "stamp_ns", "wall_time"])
            w.writeheader()
            w.writerows(kept_rows[kind])
    for p in plan:
        p.unlink()
    rec = json.loads((fr / "recording.json").read_text())
    rec["trimmed"] = dict(when=time.strftime("%Y-%m-%d %H:%M:%S"), lead_s=a.lead, tail_s=a.tail, robot_moving=moving,
                          kept=dict(color=len(kept_rows["color"]), depth=len(kept_rows["depth"]), mask=k_mask),
                          deleted_files=len(plan), deleted_gb=round(size / 1e9, 3),
                          note="frames in which the robot stands still were deleted; full tables in frames_*_full.csv")
    (fr / "recording.json").write_text(json.dumps(rec, indent=1))
    print("done")


if __name__ == "__main__":
    main()
