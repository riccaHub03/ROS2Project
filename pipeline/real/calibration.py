"""Check that the live RGB-D stream and TF use the measured calibration files."""
from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np
import yaml

from pipeline.common.report import StageError
from pipeline.frame_transformer import RobotBaseFrame, matrix_from_quaternion
from pipeline.graspgen.config import rigid_transform

STAGE = "real_calibration"


def load(source, intrinsics_yaml=None, handeye_yaml=None):
    if intrinsics_yaml is None and handeye_yaml is None:
        return None
    if source != "ros2" or intrinsics_yaml is None or handeye_yaml is None:
        raise StageError(STAGE, "use both --intrinsics-yaml and --handeye-yaml with --source ros2")

    def read(filename):
        path = Path(filename).resolve()
        data = path.read_bytes()
        return yaml.safe_load(data), {"path": str(path), "sha256": hashlib.sha256(data).hexdigest()}

    try:
        camera, camera_source = read(intrinsics_yaml)
        handeye, handeye_source = read(handeye_yaml)
        if handeye["verified_on_new_poses"] is not True:
            raise ValueError("the hand-eye calibration has not passed verification on new poses")
        base_frame, optical_frame, flange_frame = (handeye[k] for k in ("base_frame", "camera_frame", "flange_frame"))
        frames = (base_frame, optical_frame, flange_frame)
        if not all(isinstance(frame, str) and frame for frame in frames) or len(set(frames)) != len(frames):
            raise ValueError("the hand-eye YAML must name distinct base, optical and flange frames")

        # The exported monocular rectification keeps the calibrated optical axes.
        r = np.asarray(camera["rectification_matrix"]["data"], dtype=float).reshape(3, 3)
        p = np.asarray(camera["projection_matrix"]["data"], dtype=float).reshape(3, 4)
        if (not np.allclose(r, np.eye(3)) or not np.isfinite(p).all() or not np.allclose(p[:, 3], 0)
                or not np.allclose(p[2, :3], [0, 0, 1]) or p[0, 1] != 0 or p[1, 0] != 0
                or min(p[0, 0], p[1, 1]) <= 0):
            raise ValueError("expected a monocular rectified projection in the original optical frame")
        raw_k = np.asarray(camera["camera_matrix"]["data"], dtype=float).reshape(3, 3)
        raw_d = np.asarray(camera["distortion_coefficients"]["data"], dtype=float)
        width, height = int(camera["image_width"]), int(camera["image_height"])
        handeye_camera = handeye["intrinsics"]
        expected_k = np.array([[handeye_camera["fx_px"], 0, handeye_camera["cx_px"]],
                               [0, handeye_camera["fy_px"], handeye_camera["cy_px"]], [0, 0, 1]], dtype=float)
        expected_d = np.asarray(handeye_camera["distortion_k1_k2_p1_p2_k3"], dtype=float)
        if ((width, height) != (handeye_camera["image_width_px"], handeye_camera["image_height_px"])
                or min(width, height) <= 0 or min(raw_k[0, 0], raw_k[1, 1]) <= 0
                or camera["distortion_model"] != "plumb_bob"
                or camera["distortion_model"] != handeye_camera["distortion_model"]
                or not np.isfinite(raw_k).all() or not np.isfinite(raw_d).all()
                or not np.array_equal(raw_k, expected_k) or raw_d.shape != (5,)
                or not np.array_equal(raw_d, expected_d)):
            raise ValueError("the hand-eye result was obtained with different camera intrinsics")
        return {
            "intrinsics": camera_source, "handeye": handeye_source,
            "base_frame": base_frame, "optical_frame": optical_frame, "flange_frame": flange_frame,
            "image_size": [width, height],
            "rectified_fx_fy_cx_cy": [float(p[0, 0]), float(p[1, 1]), float(p[0, 2]), float(p[1, 2])],
            "T_base_color_optical": rigid_transform(handeye["T_base_color_optical"], "T_base_color_optical").tolist(),
        }
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise StageError(STAGE, f"invalid live calibration files: {exc}") from exc


def check_base(config, expected):
    base = RobotBaseFrame.from_config(config)
    if base.frame_id != expected["base_frame"] or not (
            np.allclose(base.position, 0) and np.allclose(base.rotation, np.eye(3))):
        raise StageError(STAGE, "the calibrated run requires environment.kuka_base to match the measured base frame "
                         "with an identity pose; express the scene in that same frame")


def live_overrides(ros, expected):
    options = dict(ros or {})
    options["world_frame"] = options.get("world_frame") or expected["base_frame"]
    options["ee_frame"] = options.get("ee_frame") or expected["flange_frame"]
    return options


def check_live(frame, config, expected):
    check_base(config, expected)
    if (frame.world_frame, frame.camera_frame) != (expected["base_frame"], expected["optical_frame"]):
        raise StageError(STAGE, "live frames differ from the calibration: use the calibrated base as --world-frame "
                         "and the calibrated optical frame for the RGB-D stream")
    i = frame.intrinsics
    if (frame.distortion_nonzero or [i.width, i.height] != expected["image_size"]
            or not np.allclose([i.fx, i.fy, i.cx, i.cy], expected["rectified_fx_fy_cx_cy"], rtol=0, atol=1e-4)):
        raise StageError(STAGE, "the rectified CameraInfo does not match the intrinsics YAML")
    if frame.camera_pose_world is None or not frame.tf_at_color_stamp:
        raise StageError(STAGE, "missing measured camera TF at the RGB-D timestamp")
    if frame.ee_pose_world is None:
        raise StageError(STAGE, "missing measured robot flange or TCP TF at the RGB-D timestamp")
    position, quaternion = frame.camera_pose_world
    measured = np.asarray(expected["T_base_color_optical"])
    if (not np.allclose(position, measured[:3, 3], rtol=0, atol=1e-6)
            or not np.allclose(matrix_from_quaternion(quaternion), measured[:3, :3], rtol=0, atol=1e-6)):
        raise StageError(STAGE, "published camera TF differs from the verified hand-eye YAML")
    if frame.depth_frames_used != 1 or frame.depth_valid_fraction < 0.5:
        raise StageError(STAGE, "the calibrated run requires one measured aligned depth frame with at least 50% valid pixels")
