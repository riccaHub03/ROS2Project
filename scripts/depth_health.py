#!/usr/bin/env python3
"""Optional step 1b: D456 depth self-check with Intel's on-chip calibration (OCC), read-only by default.
Stop scripts/camera.sh first (the camera can only be opened by one program). Point the camera at a flat, textured
surface (table, wall; the IR projector is on) 0.5-1.0 m away that fills most of the view, and keep it still.
Run with the venv that has pyrealsense2:
  ~/ros2_workspaces/humble/third_party/venv_m3t_l2/bin/python scripts/depth_health.py
  ... --write     # only if the health is poor: writes the new table into the camera (asks for 'yes' first)
Intel's reading of the health value: |h| < 0.25 good, 0.25-0.75 can be improved, > 0.75 should be recalibrated."""
import argparse
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RESULTS = Path(os.environ.get("CALIB_RESULTS", ROOT / "results"))   # tests set this to results/tests/...


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--speed", type=int, default=2, help="0 very fast ... 3 slow, 4 white wall")
    a = ap.parse_args()
    try:
        import pyrealsense2 as rs
    except ImportError:
        sys.exit("pyrealsense2 missing: run with ~/ros2_workspaces/humble/third_party/venv_m3t_l2/bin/python")
    ctx = rs.context()
    if len(ctx.devices) == 0:
        sys.exit("no RealSense device (plugged in? scripts/camera.sh still running?)")
    dev = ctx.devices[0]
    info = {k: dev.get_info(getattr(rs.camera_info, k)) for k in ("name", "serial_number", "firmware_version",
                                                                    "usb_type_descriptor") if dev.supports(getattr(rs.camera_info, k))}
    print("device:", info)
    pipe, cfg = rs.pipeline(ctx), rs.config()
    cfg.enable_device(info["serial_number"])
    cfg.enable_stream(rs.stream.depth, 256, 144, rs.format.z16, 90)     # OCC runs on this special profile
    prof = pipe.start(cfg)
    try:
        for _ in range(30):
            pipe.wait_for_frames()
        acd = prof.get_device().as_auto_calibrated_device()
        args = json.dumps({"calib type": 0, "speed": a.speed, "scan parameter": 0, "adjust both sides": 0,
                           "white_wall_mode": 1 if a.speed == 4 else 0})
        print("running on-chip calibration (keep the camera still) ...")
        t0 = time.time()
        table, health = acd.run_on_chip_calibration(args, lambda p: None, 30000)
        h = health[0] if isinstance(health, (tuple, list)) else health
        verdict = "good" if abs(h) < 0.25 else "can be improved" if abs(h) < 0.75 else "should be recalibrated"
        print(f"health {h:+.3f} ({verdict}); took {time.time() - t0:.1f} s")
        out = RESULTS / time.strftime("depth_health_%Y%m%d_%H%M%S")
        out.mkdir(parents=True, exist_ok=False)
        (out / "depth_health.json").write_text(json.dumps(dict(device=info, health=list(health) if isinstance(
            health, (tuple, list)) else health, verdict=verdict, speed=a.speed, written=False), indent=1))
        if a.write:
            if input("write the new calibration table into the camera? type yes: ").strip() != "yes":
                print("not written")
            else:
                acd.set_calibration_table(table)
                acd.write_calibration()
                (out / "depth_health.json").write_text(json.dumps(dict(device=info, health=list(health) if isinstance(
                    health, (tuple, list)) else health, verdict=verdict, speed=a.speed, written=True), indent=1))
                print("written. Factory table can be restored with rs-enumerate-devices / realsense-viewer "
                      "(Reset to factory calibration).")
        print(f"saved {out}")
    finally:
        pipe.stop()


if __name__ == "__main__":
    main()
