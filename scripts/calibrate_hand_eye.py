#!/usr/bin/env python3
"""Hand–eye eye-to-hand: camera fissa, scacchiera avvitata alla flangia.

"collect" registra gli angoli e la TF base←flangia al timestamp dell'immagine.
Spostare il robot manualmente fra una cattura e l'altra. Acquisire a robot
fermo, mantenendo visibile la stessa faccia della scacchiera. Variare la
rotazione su almeno due assi e mantenere il verso della scacchiera entro
circa 45° nell'immagine rispetto alla prima posa.

"solve" stima base←camera ottica e flangia←scacchiera. Per la verifica
indipendente, usare "collect" una seconda volta con almeno sei pose nuove,
senza cambiare il montaggio, e passare il secondo file a --verify-samples.
Lo script legge ROS 2 e non invia comandi di movimento.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shlex
import sys
import time

import numpy as np
import yaml

# Gli script si possono eseguire direttamente dalla radice della repo.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pipeline.frame_transformer import matrix_from_quaternion, quaternion_from_matrix
from pipeline.common.report import StageError
from pipeline.graspgen.config import rigid_transform
from pipeline.real.ros_camera import DEFAULT_OPTIONS, _import_ros, image_to_rgb, transform_to_pose


def intrinsics(path: Path) -> dict:
    src = yaml.safe_load(path.read_text(encoding="utf-8"))  # Legge anche il JSON delle calibrazioni precedenti.
    if not isinstance(src, dict):
        raise ValueError(f"File delle intrinseche non valido: {path}")
    if "camera_matrix" in src:
        k = np.asarray(src["camera_matrix"]["data"], dtype=float).reshape(3, 3)
        if not np.isfinite(k).all() or not np.allclose(k[2], [0, 0, 1]) or k[0, 1] != 0 or k[1, 0] != 0:
            raise ValueError("Matrice CameraInfo non valida o con skew")
        src = {"image_width_px": src["image_width"], "image_height_px": src["image_height"],
               "fx_px": float(k[0, 0]), "fy_px": float(k[1, 1]),
               "cx_px": float(k[0, 2]), "cy_px": float(k[1, 2]),
               "distortion_model": src["distortion_model"],
               "distortion_k1_k2_p1_p2_k3": src["distortion_coefficients"]["data"]}
    fields = ("image_width_px", "image_height_px", "fx_px", "fy_px", "cx_px", "cy_px",
              "distortion_model", "distortion_k1_k2_p1_p2_k3")
    result = {key: src[key] for key in fields}
    camera_parameters(result)
    return result


def camera_parameters(model):
    fx, fy, cx, cy = (float(model[k]) for k in ("fx_px", "fy_px", "cx_px", "cy_px"))
    dist = np.asarray(model["distortion_k1_k2_p1_p2_k3"], dtype=float)
    if (model["distortion_model"] != "plumb_bob" or dist.shape != (5,)
            or not np.isfinite([fx, fy, cx, cy, *dist]).all() or min(fx, fy) <= 0):
        raise ValueError("Intrinseche plumb_bob non valide")
    if min(int(model[k]) for k in ("image_width_px", "image_height_px")) <= 0:
        raise ValueError("Risoluzione non valida")
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), dist


def matrix(rotation, translation):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = np.asarray(translation).reshape(3)
    return rigid_transform(result, "posa")


def board_points(pattern, square_mm):
    if len(pattern) != 2 or min(pattern) < 3 or pattern[0] == pattern[1]:
        raise ValueError("Usare una scacchiera rettangolare con almeno 3 angoli interni per lato")
    if not np.isfinite(square_mm) or square_mm <= 0:
        raise ValueError("Indicare il lato del quadrato misurato in millimetri")
    points = np.zeros((pattern[0] * pattern[1], 3))
    points[:, :2] = np.mgrid[:pattern[0], :pattern[1]].T.reshape(-1, 2) * (square_mm / 1000)
    return points


def ordered_pixels(samples, pattern, reference=None):
    """Mantiene lo stesso angolo iniziale anche se OpenCV inverte l'ordine di 180°."""
    result = []
    cols, rows = pattern
    for sample in samples:
        pixels = np.asarray(sample["corners_px"], dtype=float)
        if pixels.shape != (rows * cols, 2) or not np.isfinite(pixels).all():
            raise ValueError("Numero o coordinate degli angoli non validi")
        # Direzione media delle righe, dal primo all'ultimo angolo.
        grid = pixels.reshape(rows, cols, 2)
        direction = (grid[:, -1] - grid[:, 0]).mean(axis=0)
        length = np.linalg.norm(direction)
        if length == 0:
            raise ValueError("Angoli degeneri")
        direction /= length
        if reference is None:
            reference = direction
        dot = float(direction @ reference)
        if abs(dot) < 0.5:
            raise ValueError("Ambiguità del verso della scacchiera. Mantenere lo stesso orientamento nell'immagine.")
        result.append(np.ascontiguousarray(pixels if dot > 0 else pixels[::-1]))
    return result, reference


def collect(args, cv):
    model = intrinsics(args.intrinsics)
    pattern = tuple(int(x) for x in args.pattern.lower().split("x"))
    board_points(pattern, args.square_mm)
    if args.base_frame == args.flange_frame or args.timeout <= 0 or not np.isfinite(args.timeout):
        raise ValueError("Servono frame base e flangia distinti e un timeout positivo")
    size = int(model["image_width_px"]), int(model["image_height_px"])
    rclpy, _, qos, Time, _, Image, Buffer, TransformListener = _import_ros()
    rclpy.init()
    node = rclpy.create_node("calibrate_hand_eye")
    received = []

    def on_image(msg):
        received[:] = [msg]

    node.create_subscription(Image, args.color_topic, on_image, qos)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    samples = []
    camera_frame = None
    stamps = set()
    try:
        # L'apertura esclusiva preserva le acquisizioni già raccolte.
        with args.output.open("x", encoding="utf-8") as dataset:
            while input(f"{len(samples)} pose salvate. Invio a robot fermo, q per uscire: ").strip().lower() != "q":
                trigger = node.get_clock().now()
                deadline = time.monotonic() + args.timeout
                pair = None
                while rclpy.ok() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if not received:
                        continue
                    image = received[-1]
                    stamp = image.header.stamp
                    key = (stamp.sec, stamp.nanosec)
                    if key == (0, 0) or key in stamps:
                        continue
                    when = Time.from_msg(stamp)
                    if when.nanoseconds < trigger.nanoseconds:
                        continue
                    if buffer.can_transform(args.base_frame, args.flange_frame, when):
                        pose = buffer.lookup_transform(args.base_frame, args.flange_frame, when)
                        pair = image, pose, key
                        break
                if pair is None:
                    print("Scatto saltato. Manca un'immagine nuova con TF base←flangia allo stesso timestamp.")
                    continue
                image, pose, key = pair
                frame = image.header.frame_id
                if not frame or frame in (args.base_frame, args.flange_frame):
                    raise ValueError("Il topic colore deve dichiarare il frame ottico della camera")
                if camera_frame is not None and frame != camera_frame:
                    raise ValueError("Il frame ottico è cambiato durante l'acquisizione")
                if (image.width, image.height) != size:
                    raise ValueError(f"Il topic colore deve avere la risoluzione delle intrinseche {size}")
                gray = cv.cvtColor(image_to_rgb(image), cv.COLOR_RGB2GRAY)
                found, corners = cv.findChessboardCornersSB(gray, pattern)
                if not found:
                    print("Scatto saltato. Non sono visibili tutti gli angoli della scacchiera.")
                    continue
                xyz, quat = transform_to_pose(pose)
                sample = {"stamp": list(key), "corners_px": corners.reshape(-1, 2).tolist(),
                          "T_base_flange": matrix(matrix_from_quaternion(quat), xyz).tolist()}
                try:
                    ordered_pixels([*samples[:1], sample], pattern)
                except ValueError as exc:
                    print(f"Scatto saltato. {exc}")
                    continue
                if not samples:
                    root_optical = np.eye(4)
                    if args.camera_root_frame != frame:
                        if not buffer.can_transform(args.camera_root_frame, frame, Time()):
                            raise ValueError(f"TF interna della camera assente: {args.camera_root_frame} ← {frame}. "
                                             "Indicare la radice della camera con --camera-root-frame.")
                        internal = buffer.lookup_transform(args.camera_root_frame, frame, Time())
                        position, orientation = transform_to_pose(internal)
                        root_optical = matrix(matrix_from_quaternion(orientation), position)
                    camera_frame = frame
                    metadata = {"intrinsics": model, "pattern": pattern, "square_mm": args.square_mm,
                                "base_frame": args.base_frame, "flange_frame": args.flange_frame,
                                "camera_frame": frame, "camera_root_frame": args.camera_root_frame,
                                "T_camera_root_color_optical": root_optical.tolist()}
                    dataset.write(json.dumps(metadata) + "\n")
                dataset.write(json.dumps(sample) + "\n")
                dataset.flush()
                samples.append(sample)
                stamps.add(key)
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        listener.unregister()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(f"{len(samples)} pose salvate in {args.output}")
    return 0 if samples else 1


def load_samples(path):
    with path.open(encoding="utf-8") as f:
        records = [json.loads(line) for line in f if line.strip()]
    if len(records) < 2:
        raise ValueError(f"Nessuna posa in {path}")
    metadata, *samples = records
    stamps = [tuple(sample["stamp"]) for sample in samples]
    if (any(len(stamp) != 2 or stamp == (0, 0) for stamp in stamps)
            or len(set(stamps)) != len(stamps)):
        raise ValueError(f"Timestamp assenti o duplicati in {path}")
    return metadata, samples


def observations(cv, samples, pixels, points, k, distortion):
    base_flange, camera_board = [], []
    for sample, corners in zip(samples, pixels):
        base_flange.append(rigid_transform(sample["T_base_flange"], "T_base_flange"))
        ok, rotation, translation = cv.solvePnP(points, corners, k, distortion, flags=cv.SOLVEPNP_IPPE)
        if not ok:
            raise ValueError("PnP fallito per una posa della scacchiera")
        rotation, translation = cv.solvePnPRefineLM(points, corners, k, distortion, rotation, translation)
        pose = matrix(cv.Rodrigues(rotation)[0], translation)
        if np.min((points @ pose[:3, :3].T + pose[:3, 3])[:, 2]) <= 0:
            raise ValueError("PnP ha prodotto punti dietro il piano ottico")
        camera_board.append(pose)
    return np.asarray(base_flange), np.asarray(camera_board)


def check_rotation_spread(cv, poses):
    rotations = poses[:, :3, :3]
    vectors = np.array([cv.Rodrigues(a @ b.T)[0].ravel()
                        for i, a in enumerate(rotations) for b in rotations[:i]])
    angles = np.linalg.norm(vectors, axis=1)
    spread = float(np.degrees(angles.max()))
    axes = vectors[angles >= np.deg2rad(10)]
    if spread < 25 or not any(np.linalg.norm(np.cross(a, b)) > 0.2 * np.linalg.norm(a) * np.linalg.norm(b)
                              for i, a in enumerate(axes) for b in axes[:i]):
        raise ValueError("Pose insufficientemente diverse. Variare la flangia di almeno 25° e ruotarla su due assi.")
    return spread


def fit(cv, base_flange, camera_board):
    # T_camera_board @ T_board_flange = T_camera_base @ T_base_flange.
    # Nell'API OpenCV: world=board, camera=camera, base=flange, gripper=base robot.
    rb, tb, rc, tc = cv.calibrateRobotWorldHandEye(
        list(camera_board[:, :3, :3]), list(camera_board[:, :3, 3, None]),
        list(base_flange[:, :3, :3]), list(base_flange[:, :3, 3, None]),
        method=cv.CALIB_ROBOT_WORLD_HAND_EYE_SHAH)
    return np.linalg.inv(matrix(rc, tc)), np.linalg.inv(matrix(rb, tb))


def errors(cv, fit_result, base_flange, camera_board, pixels, points, k, distortion):
    base_camera, flange_board = fit_result
    predicted = np.linalg.inv(base_camera) @ base_flange @ flange_board
    centre = points.mean(axis=0)
    delta = (predicted[:, :3, :3] - camera_board[:, :3, :3]) @ centre
    delta += predicted[:, :3, 3] - camera_board[:, :3, 3]
    residuals = []
    for pose, corners in zip(predicted, pixels):
        if np.min((points @ pose[:3, :3].T + pose[:3, 3])[:, 2]) <= 0:
            raise ValueError("La soluzione prevede punti dietro il piano ottico")
        reprojection, _ = cv.projectPoints(points, cv.Rodrigues(pose[:3, :3])[0], pose[:3, 3], k, distortion)
        residuals.append(np.sum((reprojection.reshape(-1, 2) - corners) ** 2, axis=1))
    return float(np.sqrt(np.mean(residuals))), np.linalg.norm(delta, axis=1) * 1000


def solve(args, cv):
    metadata, samples = load_samples(args.samples)
    if len(samples) < 10:
        raise ValueError("Servono almeno 10 pose di calibrazione. Raccoglierne circa 16.")
    pattern = metadata["pattern"]
    points = board_points(pattern, metadata["square_mm"])
    k, distortion = camera_parameters(metadata["intrinsics"])
    pixels, reference = ordered_pixels(samples, pattern)
    base_flange, camera_board = observations(cv, samples, pixels, points, k, distortion)
    spread = check_rotation_spread(cv, base_flange)
    transforms = fit(cv, base_flange, camera_board)
    rms, _ = errors(cv, transforms, base_flange, camera_board, pixels, points, k, distortion)
    loo_mm = []
    for i in range(len(samples)):
        keep = np.arange(len(samples)) != i
        held_out = fit(cv, base_flange[keep], camera_board[keep])
        _, distance = errors(cv, held_out, base_flange[i:i+1], camera_board[i:i+1],
                             pixels[i:i+1], points, k, distortion)
        loo_mm.append(float(distance[0]))
    fit_ok = rms <= 0.6 and np.median(loo_mm) <= 2.5 and max(loo_mm) <= 6.0
    base_camera, flange_board = transforms
    result = {**metadata, "T_base_color_optical": base_camera.tolist(), "T_flange_board": flange_board.tolist(),
              "poses": len(samples), "rotation_spread_deg": spread, "reprojection_rms_px": rms,
              "leave_one_out_centre_median_mm": float(np.median(loo_mm)), "leave_one_out_centre_max_mm": max(loo_mm),
              "fit_passed": bool(fit_ok), "verified_on_new_poses": False}
    if args.verify_samples:
        verify_meta, verify_samples = load_samples(args.verify_samples)
        if verify_meta != metadata or len(verify_samples) < 6:
            raise ValueError("Per la verifica servono almeno 6 nuove pose con gli stessi frame, scacchiera e intrinseche")
        training_stamps = {tuple(sample["stamp"]) for sample in samples}
        if any(tuple(sample["stamp"]) in training_stamps for sample in verify_samples):
            raise ValueError("Il file di verifica contiene timestamp usati per il fit")
        verify_pixels, _ = ordered_pixels(verify_samples, pattern, reference)
        bases, boards = observations(cv, verify_samples, verify_pixels, points, k, distortion)
        for i, pose in enumerate(bases):
            comparison = np.concatenate((base_flange, bases[:i]))
            shifts = np.linalg.norm(comparison[:, :3, 3] - pose[:3, 3], axis=1)
            rotations = comparison[:, :3, :3] @ pose[:3, :3].T
            cosines = (np.trace(rotations, axis1=1, axis2=2) - 1) / 2
            if np.any((shifts < 0.002) & (cosines > np.cos(np.deg2rad(2)))):
                raise ValueError("La verifica contiene una posa già usata o ripetuta")
        verify_rms, centre_mm = errors(cv, transforms, bases, boards, verify_pixels, points, k, distortion)
        median_mm, max_mm = float(np.median(centre_mm)), float(centre_mm.max())
        verified = bool(fit_ok and median_mm <= 3.0 and max_mm <= 6.0)
        result.update(verification_poses=len(verify_samples), verification_rms_px=verify_rms,
                      verification_centre_median_mm=median_mm, verification_centre_max_mm=max_mm,
                      verified_on_new_poses=verified)
        if verified:
            root_optical = rigid_transform(metadata["T_camera_root_color_optical"], "TF interna della camera")
            base_root = base_camera @ np.linalg.inv(root_optical)
            xyz = base_root[:3, 3]
            quat = quaternion_from_matrix(base_root[:3, :3])
            command = ["ros2", "run", "tf2_ros", "static_transform_publisher"]
            for key, value in zip(("x", "y", "z", "qx", "qy", "qz", "qw"), [*xyz, *quat]):
                command.extend((f"--{key}", str(value)))
            command.extend(("--frame-id", metadata["base_frame"], "--child-frame-id", metadata["camera_root_frame"]))
            result["T_base_camera_root"] = base_root.tolist()
            result["publish_tf_command"] = shlex.join(command)
    serialized = json.dumps(result, indent=2, allow_nan=False) + "\n"
    if args.output.suffix.lower() != ".json":
        serialized = yaml.safe_dump(result, sort_keys=False)
    with args.output.open("x", encoding="utf-8") as output:
        output.write(serialized)
    print(f"Risultato in {args.output}. RMS: {rms:.3f} px. Fit: {'OK' if fit_ok else 'non superato'}.")
    if "publish_tf_command" in result:
        print(result["publish_tf_command"])
    else:
        print("TF non pubblicata. Controllare le metriche e la verifica su pose nuove.")
    return 0 if fit_ok and (not args.verify_samples or result["verified_on_new_poses"]) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="action", required=True)
    capture = sub.add_parser("collect", help="Registra coppie di angoli e pose flangia da ROS 2")
    capture.add_argument("--intrinsics", type=Path, default=Path("data/calibration/camera_intrinsics.yaml"),
                         help="YAML CameraInfo o JSON delle calibrazioni precedenti")
    capture.add_argument("--pattern", required=True, help="Angoli interni (ad esempio 4x6)")
    capture.add_argument("--square-mm", type=float, required=True, help="Lato misurato di un quadrato")
    capture.add_argument("--color-topic", default=DEFAULT_OPTIONS["color_topic"])
    capture.add_argument("--base-frame", default="lbr_link_0")
    capture.add_argument("--flange-frame", default="lbr_link_ee")
    capture.add_argument("--camera-root-frame", default="camera_link", help="Radice della TF interna della D456")
    capture.add_argument("--timeout", type=float, default=8, help="Secondi di attesa immagine e TF")
    capture.add_argument("--output", type=Path, required=True, help="Nuovo file JSON Lines delle pose")
    estimate = sub.add_parser("solve", help="Calcola la calibrazione da coppie già registrate")
    estimate.add_argument("--samples", type=Path, required=True)
    estimate.add_argument("--verify-samples", type=Path, help="File separato con pose nuove")
    estimate.add_argument("--output", type=Path, default=Path("data/calibration/handeye_result.yaml"),
                          help="Nuovo risultato .yaml oppure .json legacy")
    args = parser.parse_args()
    if args.action == "solve" and args.output.suffix.lower() not in (".yaml", ".yml", ".json"):
        parser.error("--output richiede un file .yaml, .yml o .json per solve")
    try:
        import cv2
    except ImportError as exc:
        parser.exit(1, f"OpenCV è richiesto nell'ambiente Python: {exc}\n")
    try:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        return (collect if args.action == "collect" else solve)(args, cv2)
    except (ValueError, KeyError, TypeError, OSError, StageError, yaml.YAMLError, cv2.error, np.linalg.LinAlgError) as exc:
        parser.exit(1, f"Calibrazione: {exc}\n")


if __name__ == "__main__":
    sys.exit(main())
