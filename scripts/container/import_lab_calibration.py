#!/usr/bin/env python3
"""Porta la calibrazione del laboratorio (third_party/iiwa_d456_calibration) nei file che la pipeline reale usa.

La procedura ufficiale di calibrazione e' quella del laboratorio (vedi docs/guida/02-camera-realsense.md). Il suo risultato,
handeye.json o config/handeye_current.json (piu' facoltativamente verify.json della verifica su pose nuove), diventa:

  data/calibration/camera_intrinsics.yaml   CameraInfo YAML (intrinseche con cui e' stata fatta la mano-occhio)
  data/calibration/handeye_result.yaml      mano-occhio nel formato di pipeline.real.calibration (--handeye-yaml)

  python3 scripts/container/import_lab_calibration.py --handeye config/calibration/lab_cell_20261203.json    # calibrazione del 3/12
  python3 scripts/container/import_lab_calibration.py --handeye <...>/solve_<ora>/handeye.json --verify <...>/verify_<ora>/verify.json

Non serve ROS. "Verificata su pose nuove" (necessario alla pipeline) solo se la verifica del laboratorio e' GOOD ed entro le
soglie del progetto (mediana <= 3 mm, massimo <= 6 mm). I file esistenti non si sovrascrivono senza --force.
"""
from __future__ import annotations

import argparse
import json
import shlex
import sys
import time
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
MAX_MEDIAN_MM, MAX_MAX_MM = 3.0, 6.0          # soglie della verifica, le stesse di scripts/container/calibrate_hand_eye.py


def quat_to_matrix(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(r: np.ndarray) -> list[float]:
    w = np.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = np.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2
    x, y, z = np.copysign(x, r[2, 1] - r[1, 2]), np.copysign(y, r[0, 2] - r[2, 0]), np.copysign(z, r[1, 0] - r[0, 1])
    return [float(x), float(y), float(z), float(w)]


def transform(block, label: str) -> np.ndarray:
    """Blocco del laboratorio ({matrix} oppure {xyz_m, quat_xyzw}) -> 4x4 rigida, controllata."""
    if block is None:
        raise ValueError(f"manca {label}")
    if "matrix" in block:
        t = np.asarray(block["matrix"], float)
    else:
        t = np.eye(4)
        t[:3, :3] = quat_to_matrix(block["quat_xyzw"])
        t[:3, 3] = np.asarray(block["xyz_m"], float)
    r = t[:3, :3]
    if (t.shape != (4, 4) or not np.isfinite(t).all() or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-6)
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-4) or abs(np.linalg.det(r) - 1) > 1e-4):
        raise ValueError(f"{label} non e' una trasformazione rigida 4x4")
    return t


def camera_info_yaml(width: int, height: int, k: np.ndarray, d: list[float], name: str, calibration: dict) -> dict:
    def mat(rows, cols, data):
        return {"rows": rows, "cols": cols, "data": [float(v) for v in np.asarray(data, float).ravel()]}
    return {"image_width": width, "image_height": height, "camera_name": name,
            "camera_matrix": mat(3, 3, k), "distortion_model": "plumb_bob", "distortion_coefficients": mat(1, 5, d),
            "rectification_matrix": mat(3, 3, np.eye(3)), "projection_matrix": mat(3, 4, np.column_stack((k, np.zeros(3)))),
            "calibration": calibration}


def convert(handeye: dict, verify: dict | None, width: int, height: int, flange_frame: str, root_frame: str,
            source: dict) -> tuple[dict, dict]:
    k = np.asarray(handeye["K"], float)
    d = [float(v) for v in handeye["D"]]
    if k.shape != (3, 3) or k[0, 1] != 0 or k[1, 0] != 0 or not np.allclose(k[2], [0, 0, 1]) or len(d) != 5:
        raise ValueError("K (3x3 senza skew) e D (5 coefficienti plumb_bob) attesi nel file del laboratorio")
    if not (0 < k[0, 2] < width and 0 < k[1, 2] < height):
        raise ValueError(f"il centro ottico ({k[0, 2]:.1f}, {k[1, 2]:.1f}) non sta in {width}x{height}: --image-size sbagliato?")
    base_optical = transform(handeye["T_base_color_optical"], "T_base_color_optical")
    flange_board = transform(handeye.get("T_flange_board"), "T_flange_board") if handeye.get("T_flange_board") else None
    base_root = transform(handeye["T_base_camera_link"], "T_base_camera_link") if handeye.get("T_base_camera_link") else None
    metrics = handeye.get("metrics", {})
    loo = metrics.get("leave_one_out", {})
    board = handeye.get("board", {})
    fit = handeye.get("verdict") == "GOOD"

    intrinsics = {"image_width_px": width, "image_height_px": height, "fx_px": float(k[0, 0]), "fy_px": float(k[1, 1]),
                  "cx_px": float(k[0, 2]), "cy_px": float(k[1, 2]), "distortion_model": "plumb_bob",
                  "distortion_k1_k2_p1_p2_k3": d}
    result = {
        "intrinsics": intrinsics,
        # angoli interni = quadrati - 1, sia per la scacchiera semplice sia per la ChArUco (calib/board.py del laboratorio)
        "pattern": f"{int(board['squares_x']) - 1}x{int(board['squares_y']) - 1}" if "squares_x" in board else None,
        "board_kind": board.get("kind", "charuco"),
        "square_mm": round(float(board["square_m"]) * 1000, 4) if "square_m" in board else None,
        "base_frame": handeye["base_frame"], "flange_frame": flange_frame, "camera_frame": handeye["camera_frame"],
        "camera_root_frame": root_frame,
        "T_base_color_optical": base_optical.tolist(),
        "T_flange_board": flange_board.tolist() if flange_board is not None else None,
        "poses": metrics.get("samples_used"),
        "rotation_spread_deg": metrics.get("flange_rotation_span_deg"),
        "reprojection_rms_px": metrics.get("rms_px"),
        "leave_one_out_centre_median_mm": loo.get("board_centre_mm_median"),
        "leave_one_out_centre_max_mm": loo.get("board_centre_mm_max"),
        "camera_position_sigma_mm": metrics.get("camera_position_sigma_mm"),
        "depth_bias_mm": (metrics.get("depth_on_board") or {}).get("bias_mm_median"),
        "fit_passed": fit,
        "verified_on_new_poses": False,
    }
    if verify is not None:
        median, worst = verify.get("median_centre_mm"), verify.get("max_centre_mm")
        rows = verify.get("rows")
        verified = bool(fit and verify.get("verdict") == "GOOD" and median is not None and worst is not None
                        and median <= MAX_MEDIAN_MM and worst <= MAX_MAX_MM)
        result.update(verification_poses=verify.get("poses", len(rows) if isinstance(rows, list) else None),
                      verification_rms_px=verify.get("median_px"), verification_centre_median_mm=median,
                      verification_centre_max_mm=worst, verified_on_new_poses=verified)
    if result["verified_on_new_poses"] and base_root is not None:
        xyz, quat = base_root[:3, 3], matrix_to_quat(base_root[:3, :3])
        command = ["ros2", "run", "tf2_ros", "static_transform_publisher"]
        for key, value in zip(("x", "y", "z", "qx", "qy", "qz", "qw"), [*xyz, *quat]):
            command.extend((f"--{key}", f"{value:.8f}"))
        command.extend(("--frame-id", result["base_frame"], "--child-frame-id", root_frame))
        result["T_base_camera_root"] = base_root.tolist()
        result["T_camera_root_color_optical"] = (np.linalg.inv(base_root) @ base_optical).tolist()
        result["publish_tf_command"] = shlex.join(command)
        # con il ponte da Windows non c'e' camera_link: la TF va pubblicata direttamente fino al frame ottico
        xyz, quat = base_optical[:3, 3], matrix_to_quat(base_optical[:3, :3])
        command = ["ros2", "run", "tf2_ros", "static_transform_publisher"]
        for key, value in zip(("x", "y", "z", "qx", "qy", "qz", "qw"), [*xyz, *quat]):
            command.extend((f"--{key}", f"{value:.8f}"))
        command.extend(("--frame-id", result["base_frame"], "--child-frame-id", result["camera_frame"]))
        result["publish_tf_command_optical"] = shlex.join(command)
    result["source"] = source
    calibration = {"source": "factory_camera_info" if str(handeye.get("intrinsics", "")).startswith("factory") else
                   str(handeye.get("intrinsics", "laboratorio")), "imported_from": source, "imported_at":
                   time.strftime("%Y-%m-%dT%H:%M:%S"), "calibrated_at": str(handeye.get("created", ""))[:19].replace(" ", "T")}
    return camera_info_yaml(width, height, k, d, "d456_color", calibration), result


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--handeye", required=True, type=Path, help="handeye.json / handeye_current.json del laboratorio")
    ap.add_argument("--verify", type=Path, help="verify.json della verifica su pose nuove (se non e' gia' nel file --handeye)")
    ap.add_argument("--image-size", default="1280x720", help="risoluzione del colore usata nella calibrazione (1280x720)")
    ap.add_argument("--flange-frame", default="lbr_link_ee")
    ap.add_argument("--camera-root-frame", default="camera_link", help="radice della TF della camera (realsense2_camera)")
    ap.add_argument("--out-dir", type=Path, default=ROOT / "data/calibration")
    ap.add_argument("--force", action="store_true", help="sovrascrive i file esistenti")
    args = ap.parse_args()

    handeye = json.loads(args.handeye.read_text(encoding="utf-8"))
    verify = json.loads(args.verify.read_text(encoding="utf-8")) if args.verify else handeye.get("verify")
    width, height = (int(v) for v in args.image_size.lower().split("x"))
    source = {"handeye": str(args.handeye), "verify": str(args.verify) if args.verify else ("embedded" if verify else None),
              "toolkit": "third_party/iiwa_d456_calibration"}
    try:
        intrinsics, result = convert(handeye, verify, width, height, args.flange_frame, args.camera_root_frame, source)
    except (KeyError, TypeError, ValueError) as exc:
        print(f"File del laboratorio non valido: {exc}", file=sys.stderr)
        return 1
    args.out_dir.mkdir(parents=True, exist_ok=True)
    outputs = {args.out_dir / "camera_intrinsics.yaml": intrinsics, args.out_dir / "handeye_result.yaml": result}
    existing = [p for p in outputs if p.exists()]
    if existing and not args.force:
        print("Esistono gia': " + ", ".join(map(str, existing)) + ". Usa --force per sostituirli.", file=sys.stderr)
        return 1
    for path, data in outputs.items():
        path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
        print(f"scritto {path}")
    t = np.asarray(result["T_base_color_optical"])
    print(f"camera in {result['base_frame']}: x {t[0, 3]:+.4f}  y {t[1, 3]:+.4f}  z {t[2, 3]:+.4f} m; "
          f"fit {'OK' if result['fit_passed'] else 'NON superato'}; verificata su pose nuove: "
          f"{'SI' if result['verified_on_new_poses'] else 'NO (la pipeline la rifiutera)'}")
    if "publish_tf_command" in result:
        print("TF per realsense2_camera:  " + result["publish_tf_command"])
        print("TF col ponte da Windows:   " + result["publish_tf_command_optical"])
    return 0 if result["verified_on_new_poses"] else 2


if __name__ == "__main__":
    sys.exit(main())
