"""scripts/container/import_lab_calibration.py: dalla calibrazione del laboratorio (third_party/iiwa_d456_calibration) ai file della pipeline."""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

from pipeline.common.report import StageError
from pipeline.real import calibration
from scripts.container import import_lab_calibration as lab

ROOT = Path(__file__).resolve().parents[1]
LAB_CELL = ROOT / "config/calibration/lab_cell_20261203.json"
MOCK = ROOT / "third_party/iiwa_d456_calibration/results/tests/mock_e2e_20261124_135242"
MOCK_HANDEYE = MOCK / "handeye_20261124_135311/solve_20261124_135433/handeye.json"
MOCK_VERIFY = MOCK / "verify_20261124_135433/verify.json"


def run(*args):
    return subprocess.run([sys.executable, "-B", str(ROOT / "scripts/container/import_lab_calibration.py"), *map(str, args)],
                          capture_output=True, text=True)


class ImportLabCalibrationTests(unittest.TestCase):
    def test_lab_cell_20261203_is_accepted_by_the_pipeline(self):
        with tempfile.TemporaryDirectory() as tmp:
            done = run("--handeye", LAB_CELL, "--out-dir", tmp)
            self.assertEqual(done.returncode, 0, done.stderr)
            expected = calibration.load("ros2", f"{tmp}/camera_intrinsics.yaml", f"{tmp}/handeye_result.yaml")
            self.assertEqual((expected["base_frame"], expected["optical_frame"], expected["flange_frame"]),
                             ("lbr_link_0", "camera_color_optical_frame", "lbr_link_ee"))
            self.assertEqual(expected["image_size"], [1280, 720])
            np.testing.assert_allclose(np.asarray(expected["T_base_color_optical"])[:3, 3], [0.052553, 0.515555, 0.689491])
            handeye = yaml.safe_load(Path(tmp, "handeye_result.yaml").read_text())
            self.assertEqual((handeye["pattern"], handeye["square_mm"]), ("4x6", 21.45))
            # la TF pubblicata per realsense2_camera e' quella scritta dal laboratorio (TUTORIAL, appendice)
            self.assertIn("--x 0.05251600 --y 0.57467100 --z 0.68964300", handeye["publish_tf_command"])
            # il quaternione del frame ottico, ricavato dalla matrice, e' quello dell'appendice
            quat = lab.matrix_to_quat(np.asarray(handeye["T_base_color_optical"])[:3, :3])
            np.testing.assert_allclose(quat, [-0.700846, 0.700509, -0.091273, 0.098845], atol=2e-5)
            # camera_link -> frame ottico: la rotazione standard di una RealSense
            root_optical = np.asarray(handeye["T_camera_root_color_optical"])
            np.testing.assert_allclose(root_optical[:3, :3], [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], atol=0.01)

    def test_separate_verify_file_from_the_lab_toolkit(self):
        with tempfile.TemporaryDirectory() as tmp:
            done = run("--handeye", MOCK_HANDEYE, "--verify", MOCK_VERIFY, "--out-dir", tmp)
            self.assertEqual(done.returncode, 0, done.stderr)
            handeye = yaml.safe_load(Path(tmp, "handeye_result.yaml").read_text())
            self.assertTrue(handeye["verified_on_new_poses"])
            self.assertEqual(handeye["pattern"], "3x5")                    # ChArUco A4 4x6 quadrati -> 3x5 angoli interni
            calibration.load("ros2", f"{tmp}/camera_intrinsics.yaml", f"{tmp}/handeye_result.yaml")

    def test_without_verification_the_pipeline_refuses_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            done = run("--handeye", MOCK_HANDEYE, "--out-dir", tmp)
            self.assertEqual(done.returncode, 2)
            handeye = yaml.safe_load(Path(tmp, "handeye_result.yaml").read_text())
            self.assertFalse(handeye["verified_on_new_poses"])
            self.assertNotIn("publish_tf_command", handeye)
            with self.assertRaises(StageError):
                calibration.load("ros2", f"{tmp}/camera_intrinsics.yaml", f"{tmp}/handeye_result.yaml")

    def test_verification_over_threshold_is_not_verified(self):
        data = json.loads(LAB_CELL.read_text())
        data["verify"]["max_centre_mm"] = 7.0                              # oltre la soglia di 6 mm
        _, handeye = lab.convert(data, data["verify"], 1280, 720, "lbr_link_ee", "camera_link", {})
        self.assertFalse(handeye["verified_on_new_poses"])

    def test_wrong_image_size_is_rejected(self):
        data = json.loads(LAB_CELL.read_text())
        with self.assertRaises(ValueError):
            lab.convert(data, data["verify"], 640, 480, "lbr_link_ee", "camera_link", {})   # cx 646 fuori da 640

    def test_existing_files_are_not_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(run("--handeye", LAB_CELL, "--out-dir", tmp).returncode, 0)
            self.assertEqual(run("--handeye", LAB_CELL, "--out-dir", tmp).returncode, 1)
            self.assertEqual(run("--handeye", LAB_CELL, "--out-dir", tmp, "--force").returncode, 0)


if __name__ == "__main__":
    unittest.main()
