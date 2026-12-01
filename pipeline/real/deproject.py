"""Stage ``real_deprojection``: real mask + calibrated depth -> 3D instrument cloud and frames.

Input : ``real_segmentation.json`` + ``real_capture.json`` + config, and optionally ``real_refinement.json`` (the central zone
        chosen by the LLM: only that part of the instrument becomes the cloud given to GraspGen)
Output: ``real_deprojection.json`` -> data: num_points, frames{camera_optical_frame, robot_base_frame,
        end_effector_frame}
        artifacts: pointcloud_ply

Run alone:  python -m pipeline.real.deproject
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import List, Optional

import numpy as np
from PIL import Image

from pipeline.common import paths
from pipeline.common.cli import run_cli, stage_parser
from pipeline.common.ply import write_ply
from pipeline.common.reconstruction import CameraModel, reconstruct
from pipeline.common.report import StageError, StageReport, file_sha256, stage_run
from pipeline.common.scene import ee_reference_source, round_list
from pipeline.config_loader import load_environment_config
from pipeline.real import calibration

STAGE = "real_deprojection"
log = logging.getLogger(STAGE)


def run(*, segmentation_path: Optional[str] = None, capture_path: Optional[str] = None,
        config_path: Optional[str] = None, out_dir: Optional[str] = None,
        report_path: Optional[str] = None, refinement_path: Optional[str] = None) -> StageReport:
    out = paths.output_dir(out_dir)
    seg_file = paths.resolve(segmentation_path, paths.REAL_SEGMENTATION, out)
    refinement_file = Path(refinement_path) if refinement_path else None
    capture_file = paths.resolve(capture_path, paths.REAL_CAPTURE, out)
    with stage_run(STAGE, paths.output_report(report_path, paths.REAL_DEPROJECTION, out),
                   inputs={"segmentation": seg_file, "capture": capture_file, "refinement": refinement_file,
                           "config": config_path},
                   logger=log) as report:
        segmentation = StageReport.load(seg_file, expect_stage="real_segmentation")
        capture = StageReport.load(capture_file, expect_stage="real_capture")
        config = load_environment_config(config_path)
        measured_calibration = capture.data.get("calibration")
        if measured_calibration is not None:
            calibration.check_base(config, measured_calibration)

        mask_png, mask_source, refined_zone = segmentation.artifact("mask_png"), "segmentation", None
        if refinement_file is not None:
            refinement = StageReport.load(refinement_file, expect_stage="real_refinement")
            if refinement.require("source_mask_sha256") != file_sha256(mask_png):
                raise StageError(STAGE, "the refinement was made on a DIFFERENT segmentation mask: rerun the refine stage")
            if refinement.require("capture_rgb_sha256") != file_sha256(capture.artifact("rgb_png")):
                raise StageError(STAGE, "the refinement was made on a DIFFERENT capture: rerun segment and refine")
            mask_png, mask_source = refinement.artifact("mask_png"), "llm_refined_central_zone"
            refined_zone = {"keep_from": refinement.require("applied_keep_from"), "keep_to": refinement.require("applied_keep_to"),
                            "model": refinement.require("model"), "pixels_before": refinement.require("pixels_before"),
                            "pixels_after": refinement.require("pixels_after")}
        mask = np.array(Image.open(mask_png).convert("L"))
        depth = np.load(capture.artifact("depth_npy"))
        rgb = np.array(Image.open(capture.artifact("rgb_png")).convert("RGB"))
        rec = reconstruct(mask, depth, rgb, CameraModel.from_dict(capture.require("camera")), config)
        live_ee = capture.data.get("ee_reference_pose")      # posa EE letta dalla TF alla cattura (ROS 2)
        ee_pose = (live_ee["position_xyz_m"], live_ee["quaternion_xyzw"]) if live_ee else None

        cloud = out / "real_deprojection_cloud.ply"
        write_ply(cloud, rec.points_base, rec.colors)
        report.artifacts = {"pointcloud_ply": str(cloud)}
        # Physical-motion clearance: only measured depth + calibrated intrinsics + verified extrinsics
        verified = bool(capture.data.get("motion_safe", False))
        report.data = {"pointcloud_units": "m", "geometry_verified_for_motion": verified, "motion_safe": verified,
                       "depth_source": capture.data.get("depth_source"),
                       "geometry_verification_note": (
                           "Measured RGB-D depth, calibrated intrinsics and verified extrinsics" if verified else
                           "No measured RGB-D depth, calibrated intrinsics or verified extrinsic calibration"),
                       "mask_source": mask_source, "refined_zone": refined_zone,
                       "num_points": int(len(rec.points_base)), "frames": rec.frames(config, ee_pose),
                       "ee_reference_source": "tf" if live_ee else ee_reference_source(config),
                       "coordinate_frame_id": rec.transformer.base_frame.frame_id,
                       "robot_base_pose_world": rec.transformer.base_frame.to_dict()}
        if measured_calibration is not None:
            report.data["calibration"] = measured_calibration
        log.info("%d points | base centroid %s", len(rec.points_base), round_list(rec.centroid_base))
    return report


def main(argv: Optional[List[str]] = None) -> int:
    parser = stage_parser(__doc__.splitlines()[0])
    parser.add_argument("--segmentation", default=None, help="real_segmentation.json")
    parser.add_argument("--refinement", default=None, help="real_refinement.json: use the LLM-chosen central zone as the mask")
    parser.add_argument("--capture", default=None, help="real_capture.json")
    return run_cli(parser, lambda a: run(segmentation_path=a.segmentation, capture_path=a.capture,
                                         config_path=a.config, out_dir=a.out_dir, report_path=a.report,
                                         refinement_path=a.refinement), argv)


if __name__ == "__main__":
    raise SystemExit(main())
