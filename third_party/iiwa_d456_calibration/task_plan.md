# Task Plan: camera setup, intrinsics check and hand-eye calibration for the real sorting cell

## Goal
When the D456 is plugged in (and later the iiwa 7 is on FRI), the user can run camera setup, the intrinsics check and
the eye-to-hand calibration straight away from one folder, and the result is in the frame the sorting agent uses.

## Decisions
- Eye-to-hand: camera fixed on a stand (sim mount of world_carry_or_towel_v1: opposite table edge, ~0.9 m above the
  table, 58 deg down, ~1.05 m to the work area), ChArUco board rigidly on the flange/gripper. Board-to-flange offset is
  solved, not measured.
- Board: A4 4x6 squares of 45 mm, 4X4_50 (sweep: success 0.97, 0.94 beyond 1.15 m; A3 5x7 50 mm as option).
- Robot moves itself over FRI (lbr-stack joint position command, 100 Hz cosine segments), poses generated around a
  start pose the user jogs to with the smartPAD (board_view.py helps); T1 hold-to-run, one person; resumable.
- Solver: OpenCV calibrateHandEye (5 methods, eye-to-hand inversion) + calibrateRobotWorldHandEye (2) as starts,
  then joint reprojection refinement (numpy LM, Huber). Andreff/Li are off by ~30 mm in this geometry: start = lowest RMS.
- Own FK from the lbr-stack iiwa7 xacro (config/iiwa7_lbr_stack.urdf), no TF timing dependence.
- Intrinsics: keep factory unless own fit differs > 3 sigma and > 2 px and is not worse on held-out views.
- Test outputs go to results/tests/ (CALIB_RESULTS); real runs to results/.
- Scope (user, 2026-11-23): only colour intrinsics, depth quality and camera-to-base hand-eye. Load data is not needed
  (joint position control); tool frame and gripper wait until the gripper is usable; table plane, timing, tracker and
  statistical margins are left for later.

## Phases
- [x] 1 Library: board, detection, se3, FK/IK, pose plan, solver, synthetic renderer, ROS links
- [x] 2 Synthetic tests: board sweep; hand-eye end-to-end with known truth (work-area error 0.8-1.8 mm mean with
      0.3 mm / 0.02 deg per-joint model error)
- [x] 3 Scripts: make_board, camera.sh, camera_check, depth_health, intrinsics_check, board_view, handeye_collect,
      handeye_solve, handeye_verify
- [x] 4 Mock rehearsal: lbr-stack mock + fake camera -> collect -> solve -> verify (GOOD, work area 0.74 mm mean,
      depth bias +4.1 vs +4.0 mm, held-out 0.48 mm); resume tested; camera_check / board_view on the fake camera;
      intrinsics offline test PASS
- [x] 5 Chinese procedure README_zh.md (standalone), handoff entry, memory
- [x] 6a First real run of steps 1-2 (user, 11-23 16:55-17:28): D456 USB 3.2, depth 2.96 mm at 1.21 m (model 2.89);
      intrinsics: factory kept (3 runs, 75 views combined, sigma ~1.5 px)
- [ ] 6b Hand-eye on the robot (needs the printed board on the flange; adapter question open)
- [x] 7 (user 11-23 17:3x) list of all calibrations the project needs (README_zh.md table, 9 items); standalone
      English deck slides/calibration_real_cell_iiwa_d456.pptx (11 slides, validated; no small or light text);
      private GitHub repo jackysqing-max/iiwa-d456-calibration (main, first commit 6d23d5a; images of results not
      tracked; outer sorting repo ignores the folder via .git/info/exclude only)

- [x] 8 (11-24) Deck: three 'why calibrate' slides (numbers from slides/why_numbers.py) and a robot-control section;
  motion demo demo_motion/move_demo.py (mock: 30.9 s, 3091 commands, stop within 0.25 s when the driver dies)

## Errors Encountered
- Start pose on the camera axis 0.85 m from the camera was out of reach (0.79 m from the base, 0.18 m high):
  start pose = board 25-40 cm above the work area facing the camera.
- Board posed with z toward the camera rendered mirrored: in OpenCV >= 4.7 the board frame is x right, y down, so the
  board z points away from the viewer when its printed side faces the camera.
- OpenCV 4.11 CharucoDetector corners are +0.5 px off the pixel-centre convention (0.49 px on exact images):
  extra cornerSubPix pass in Detector.detect (bias < 0.005 px).
- Renderer homography estimated by detection carried a 2-paper-pixel shift: replaced by the analytic mapping.
- `set -u` in mock_e2e.sh broke /opt/ros/humble/setup.bash (AMENT_TRACE_SETUP_FILES unbound): removed.
- camera_check plane fit used a full SVD of an 80k x 3 matrix (80k x 80k U, ~55 GB): OOM killer killed the test
  process three times (16:04-16:06; same cgroup as VS Code, VS Code itself unaffected). Thin SVD; peak 204 MB.
- Intrinsics decision by per-view RMS was blind to a 6 px fx error (PnP absorbs it): calibrateCameraExtended sigmas,
  closer and more tilted views (0.35-0.6 m, 20-45 deg).
- `pkill -f <pattern>` killed my own shell (pattern in its command line): stop test processes by PID only.
- Mock outputs landed in results/ next to future real runs: CALIB_RESULTS env var, moved to results/tests/.

## Status
Waiting for the board on the flange (adapter question open) for steps 3-5.
