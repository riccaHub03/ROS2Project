#!/usr/bin/env python3
"""Step 1: camera check, with scripts/camera.sh running.
Records device, USB link, stream rates, factory intrinsics and the camera's own TF, and measures depth noise on a
flat surface filling the middle of the image (point the camera at the table or a wall, 0.6-1.2 m away).
  python3 scripts/camera_check.py [--seconds 4]
Writes results/camera_check_<time>/ (camera_check.json, color.png, depth.png)."""
import argparse
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RESULTS = Path(os.environ.get("CALIB_RESULTS", ROOT / "results"))   # tests set this to results/tests/...
sys.path.insert(0, str(ROOT))
from calib import se3  # noqa: E402
from calib.rosio import CameraLink, Ros  # noqa: E402

BASELINE_M, DEPTH_FX_848, SUBPIXEL = 0.095, 426.0, 0.08   # D456 = D455 optics; Intel's RMS model z^2*s/(f*b)


def device_info():
    try:
        out = subprocess.run(["rs-enumerate-devices", "-s"], capture_output=True, text=True, timeout=15).stdout
    except (OSError, subprocess.TimeoutExpired) as exc:
        return dict(error=str(exc))
    rows = [ln for ln in out.splitlines() if "Intel RealSense" in ln]
    devs = []
    for ln in rows:
        parts = re.split(r"\s{2,}", ln.strip())
        devs.append(dict(raw=ln.strip(), fields=parts))
    return dict(devices=devs, raw=out)


def usb_links():
    """RealSense USB links from sysfs (read-only, does not touch the camera): speed 5000+ Mbps = USB 3."""
    out = []
    for d in Path("/sys/bus/usb/devices").glob("*"):
        try:
            if (d / "idVendor").read_text().strip() != "8086":
                continue
            out.append(dict(port=d.name, product_id=(d / "idProduct").read_text().strip(),
                            speed_mbps=int((d / "speed").read_text().strip()),
                            usb_version=(d / "version").read_text().strip(),
                            name=(d / "product").read_text().strip() if (d / "product").exists() else ""))
        except (OSError, ValueError):
            continue
    return out


def plane_fit(depth_mm, K, roi=0.3):
    h, w = depth_mm.shape
    y0, y1 = int(h * (0.5 - roi / 2)), int(h * (0.5 + roi / 2))
    x0, x1 = int(w * (0.5 - roi / 2)), int(w * (0.5 + roi / 2))
    d = depth_mm[y0:y1, x0:x1].astype(float) / 1000.0
    v, u = np.mgrid[y0:y1, x0:x1]
    m = d > 0
    fill = float(m.mean())
    if m.sum() < 500:
        return dict(fill=fill, error="too few depth pixels in the centre")
    z = d[m]
    x = (u[m] - K[0, 2]) / K[0, 0] * z
    y = (v[m] - K[1, 2]) / K[1, 1] * z
    P = np.c_[x, y, z]
    rng = np.random.default_rng(0)
    best = None
    for _ in range(200):                      # RANSAC on 3 points, inlier band 1 cm
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((P - s[0]) @ n) < 0.01
        if best is None or inl.sum() > best.sum():
            best = inl
    Q = P[best]
    c = Q.mean(0)
    n = np.linalg.svd(Q - c, full_matrices=False)[2][-1]   # thin SVD: a full one would need N x N memory
    res = (Q - c) @ n
    dist = float(np.median(z))
    expected = dist ** 2 * SUBPIXEL / (DEPTH_FX_848 * BASELINE_M)
    tilt = float(np.degrees(np.arccos(abs(n[2]))))
    return dict(fill=fill, inlier_fraction=float(best.mean()), distance_m=dist, plane_rms_mm=float(res.std() * 1000),
                expected_rms_mm=float(expected * 1000), surface_tilt_deg=tilt)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=4.0)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    out = Path(a.out) if a.out else RESULTS / time.strftime("camera_check_%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=False)
    report = dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), device=device_info(), usb=usb_links())
    ros = Ros("calib_camera_check")
    cam = CameraLink(ros)
    t_end = time.monotonic() + 20
    while time.monotonic() < t_end and (cam.info is None or not cam.color or not cam.depth):
        time.sleep(0.1)
    if cam.info is None or not cam.color:
        ros.close()
        sys.exit("no colour frames on /camera/camera/color/image_raw: is scripts/camera.sh running "
                 "(and was env.sh sourced in this terminal)?")
    time.sleep(a.seconds)
    K, D = cam.K_D()
    report["rates_hz"] = dict(color=round(cam.rate("color", a.seconds), 2), aligned_depth=round(cam.rate("depth", a.seconds), 2))
    report["color_info"] = dict(width=cam.info.width, height=cam.info.height, distortion_model=cam.info.distortion_model,
                                K=K.tolist(), D=D.tolist(), frame_id=cam.info.header.frame_id)
    T_cl = cam.camera_link_from_color()
    report["T_camera_link_color_optical"] = None if T_cl is None else se3.T_to_dict(T_cl)
    st, img = cam.latest()
    with cam.lock:
        depth = cam.depth[-1][2] if cam.depth else None
    cv2.imwrite(str(out / "color.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    report["exposure"] = dict(mean=float(gray.mean()), saturated_fraction=float((gray >= 250).mean()),
                              dark_fraction=float((gray <= 5).mean()))
    if depth is not None:
        cv2.imwrite(str(out / "depth.png"), depth)
        vis = cv2.applyColorMap(cv2.convertScaleAbs(depth, alpha=255 / 2500.0), cv2.COLORMAP_TURBO)
        vis[depth == 0] = 0
        cv2.imwrite(str(out / "depth_vis.png"), vis)
        report["depth"] = dict(fill_full_image=float((depth > 0).mean()), **plane_fit(depth, K))
    ros.close()
    (out / "camera_check.json").write_text(json.dumps(report, indent=1))
    # ---- summary
    warn = []
    devs = report["device"].get("devices", [])
    print("device:", devs[0]["raw"] if devs else report["device"])
    if not devs:
        warn.append("rs-enumerate-devices found no RealSense (plugged in? on this laptop's USB 3 port?)")
    for u in report["usb"]:
        print(f"USB: {u['name']} on port {u['port']}, USB {u['usb_version']}, {u['speed_mbps']} Mbps")
        if u["speed_mbps"] < 5000:
            warn.append(f"the camera runs at {u['speed_mbps']} Mbps (USB 2): use a USB 3 port/cable directly on the laptop")
    print(f"colour {cam.info.width}x{cam.info.height} {report['rates_hz']['color']} Hz, aligned depth "
          f"{report['rates_hz']['aligned_depth']} Hz; fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} "
          f"cy {K[1, 2]:.1f}; {cam.info.distortion_model} {np.round(D, 4).tolist()}")
    if report["rates_hz"]["color"] < 12:
        warn.append("colour rate below 12 Hz: check USB 3 and that every terminal sourced env.sh")
    if T_cl is None:
        warn.append("no camera_link -> camera_color_optical_frame on /tf_static (publish_tf off?)")
    e = report["exposure"]
    print(f"exposure: mean {e['mean']:.0f}/255, saturated {e['saturated_fraction'] * 100:.1f} %")
    if e["saturated_fraction"] > 0.02:
        warn.append("more than 2 % of the colour image is saturated: reduce direct light / glare")
    dpt = report.get("depth", {})
    if "plane_rms_mm" in dpt:
        print(f"depth centre: {dpt['distance_m']:.2f} m, fill {dpt['fill'] * 100:.0f} %, plane RMS "
              f"{dpt['plane_rms_mm']:.2f} mm (expected about {dpt['expected_rms_mm']:.2f} mm), surface tilt "
              f"{dpt['surface_tilt_deg']:.0f} deg, inliers {dpt['inlier_fraction'] * 100:.0f} %")
        if dpt["inlier_fraction"] < 0.8:
            warn.append("the image centre is not one flat surface: point it at a table or wall for the noise number")
        elif dpt["plane_rms_mm"] > 2.5 * dpt["expected_rms_mm"]:
            warn.append("depth noise well above the D456 model: run scripts/depth_health.py (on-chip self-calibration check)")
        if dpt["distance_m"] < 0.55:
            warn.append("closer than 0.55 m: the D456 minimum range is about 0.52 m at 1280x720")
    else:
        warn.append("no aligned depth frames" if not dpt else dpt.get("error", "depth check failed"))
    print("WARNINGS:\n  " + "\n  ".join(warn) if warn else "camera check: OK")
    print(f"saved {out}")


if __name__ == "__main__":
    main()
