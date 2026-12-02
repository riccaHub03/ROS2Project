"""Stadi della pipeline reale su dati VERI del laboratorio (tests/fixtures): un frame RGB-D della RealSense, la maschera di SAM 3 e
un percorso dei giunti validato. Niente camera, robot, Ollama o GraspGen: si prova cio' che si puo' provare offline."""

import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

from pipeline.common.ply import read_ply
from pipeline.common.report import StageReport
from pipeline.real import capture, deproject, fri_stream, refine

FIXTURES = Path(__file__).resolve().parent / "fixtures"
CLIP = FIXTURES / "clip_frame_300"


class ClipFrameTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.out = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def capture(self):
        return capture.run(source="clip", clip={"directory": str(CLIP), "index": 300, "depth_scale": 0.001, "crop": None},
                           out_dir=str(self.out))

    def test_capture_reads_the_real_rgbd_pair_and_its_intrinsics(self):
        report = self.capture()
        self.assertEqual(report.data["source_type"], "recorded_clip_rgbd")
        self.assertFalse(report.data["motion_safe"])                       # clip: scale assumed, pose not verified
        depth = np.load(report.artifact("depth_npy"))
        self.assertEqual(depth.shape, (720, 1280))
        valid = depth[depth > 0]
        self.assertGreater(valid.size / depth.size, 0.5)
        self.assertTrue(0.3 < float(np.median(valid)) < 2.0)                # table about 0.7-0.9 m from the camera
        self.assertEqual(report.data["camera"]["resolution_wh"], [1280, 720])

    def test_deprojection_of_the_sam3_mask_gives_an_instrument_sized_cloud(self):
        self.capture()
        StageReport("real_segmentation", artifacts={"mask_png": str(CLIP / "sam3_mask_forceps.png")},
                    data={"segmentation_backend": "sam3", "confidence_score": 0.949}).save(self.out / "real_segmentation.json")
        report = deproject.run(out_dir=str(self.out))
        points, _ = read_ply(report.artifact("pointcloud_ply"))
        self.assertGreater(len(points), 500)
        self.assertTrue(np.isfinite(points).all())
        extent = np.ptp(points, axis=0)
        self.assertTrue(0.05 < float(np.max(extent)) < 0.30, extent)        # hemostatic forceps: a few tens of cm at most

    def test_refine_geometry_finds_the_finger_rings_on_the_real_mask(self):
        mask = np.array(Image.open(CLIP / "sam3_mask_forceps.png").convert("L")) > 128
        geometry = refine.mask_axis(mask)
        holes = refine.mask_holes(mask, geometry)
        self.assertGreaterEqual(len(holes), 1)                              # the rings show up as holes
        features = refine.slice_features(geometry, holes)
        hints = refine.end_hints(features)
        self.assertEqual(hints["rings_handle_end"], hints["handle_end_hint"])
        self.assertIsNotNone(hints["handle_end_hint"])


class JointPathTests(unittest.TestCase):
    def test_the_validated_path_is_streamable_at_the_safe_speed(self):
        phases = fri_stream.load_phases(str(FIXTURES / "joint_path_pick_and_place.npz"))
        self.assertEqual(len(phases), 9)
        segments = fri_stream.build_plan(phases[0][0], phases, vmax=0.2)
        self.assertEqual([s.label for s in segments], fri_stream.PHASES)   # starts where the path starts: no approach
        for s in segments:
            self.assertLessEqual(fri_stream.max_speed(s.q, 1 / fri_stream.RATE_HZ), 0.2 + 1e-3)
        np.testing.assert_allclose(segments[-1].q[-1], phases[-1][-1], atol=1e-9)
        self.assertEqual([s.label for s in segments if s.gripper_after], ["Avvicinamento", "Chiusura pinza", "Apertura pinza"])


if __name__ == "__main__":
    unittest.main()
