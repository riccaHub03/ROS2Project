# iiwa-d456-calibration

Camera set-up, colour-intrinsics check and eye-to-hand calibration for a KUKA LBR iiwa 7 (lbr-stack, FRI 1.16) with
an Intel RealSense D456 fixed above the work area and a calibration board on the flange (ChArUco, or a plain
chessboard; the lab plate is a 5x7 chessboard designed with 21 mm squares and printed at 21.45 mm,
`config/board_chessboard_5x7_21mm.json`). Written for
the real cell of the medical-instrument sorting project (NEARLab, Politecnico di Milano).

**One-click wizard** (one person, robot in AUT): `bash handeye_oneclick.sh` opens a terminal window that walks through
checks, camera, driver, start pose, collection, solving, verification and wrap-up (`scripts/handeye_wizard.sh`, prompts in
Chinese). It opens the camera, driver, board-view and Cartesian-jog windows itself (each with its own title), checks every
result, and writes everything of the day to `results/handeye_day_<date>/`: the camera pose in the robot base as 4x4
homogeneous transforms (`T_base_camera`, its inverse, `T_base_camera_link`), a record sheet, and per-command logs; the
folder opens when the solution is ready. The robot moves only in the collection and verification steps, through
`handeye_collect.py` / `handeye_verify.py --aut` (typed `y` and a 3 s countdown every time). `--from N` continues at step
N; `--mock` rehearses on lbr-stack mock hardware with a rendered camera; automatic test: `tests/wizard_mock_test.py`.

- **Tutorial for students** (English, step by step, T1 or AUT, with the lessons and numbers of the first real
  calibration on 2026-12-03 and a code example for using the result): [TUTORIAL.md](TUTORIAL.md)
- Procedure (Chinese, step by step): [README_zh.md](README_zh.md); one-person AUT procedure behind the wizard:
  [HANDEYE_REAL_PROCEDURE_20261130_zh.md](HANDEYE_REAL_PROCEDURE_20261130_zh.md); one-page run sheet: [RUNSHEET_zh.md](RUNSHEET_zh.md)
- Usage and principles (English slides): [slides/calibration_real_cell_iiwa_d456.pdf](slides/calibration_real_cell_iiwa_d456.pdf)
- Printable boards: [board/](board/) (A4 4x6 squares of 45 mm, default; A3 5x7 of 50 mm)

## Steps

| Step | Script | Robot |
| --- | --- | --- |
| 1 camera check | `scripts/camera.sh`, `scripts/camera_check.py`, optional `scripts/depth_health.py` | no |
| 2 intrinsics check | `scripts/intrinsics_check.py` | no |
| 3 hand-eye collection | `scripts/board_view.py` (start pose), `scripts/handeye_collect.py` | T1, or AUT with `--aut` |
| 4 solve | `scripts/handeye_solve.py DIR [--install] [--square-mm S]` -> `config/handeye_current.json`; board size check `scripts/square_scan.py DIR` | no |
| 5 verify | `scripts/handeye_verify.py [--move]` | T1, or AUT with `--aut` |

Motion demo (how a program on the laptop moves the robot over lbr-stack/FRI): [demo_motion/](demo_motion/), `demo_motion/move_demo.py`, rehearsal on mock hardware with `demo_motion/test_mock.sh`.

Every terminal: `source env.sh` (ROS 2 Humble, lbr-stack, a Fast DDS profile for large camera frames).

## Layout

- `calib/`: board detection (with a fix for a +0.5 px corner offset of OpenCV 4.11's CharucoDetector), SE(3) helpers,
  iiwa 7 kinematics read from the lbr-stack model (`config/iiwa7_lbr_stack.urdf`), pose planning with a line-of-sight
  check against the arm (`visibility.py`), hand-eye solvers
  (OpenCV's seven classic methods as starts, joint reprojection refinement), ROS 2 camera and robot links
- `scripts/`: the step scripts above, `make_board.py`; the wizard (`handeye_wizard.sh`, read-only status probe
  `wizard_probe.py`, result writer `wizard_result.py`)
- `tests/`: board-size sweep, synthetic end-to-end, lbr-stack mock rehearsal with a rendered camera
  (`tests/mock_e2e.sh`), intrinsics offline test; outputs in `results/tests/`
- `results/`: real runs (images are not in git, JSON and text summaries are)

## Requirements

ROS 2 Humble with `realsense2_camera`, lbr-stack (`lbr_fri_ros2_stack`, built for the controller's FRI version),
Python 3.10 with OpenCV >= 4.7 (aruco), numpy; `pyrealsense2` only for `depth_health.py`.
