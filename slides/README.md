# Calibration deck

`calibration_real_cell_iiwa_d456.pptx` (and `.pdf`): 20 slides in English on why the real sorting cell needs
calibration, which calibrations it needs, the principles of intrinsics, depth and hand-eye, how to run the tools of
this repository, and how a program on the laptop moves the robot (motion demo). Chinese talk script: `SPEECH_zh.md`.

Figures of the principle slides: `/usr/bin/python3 make_principle_figs.py` (needs matplotlib and OpenCV; not run by
`build.sh`). Style rule: no small or
light-coloured annotation text (body >= 15 pt, tables and code >= 14 pt, dark text only, no footer or slide numbers).

Rebuild: `./build.sh` — runs `node build_deck.js` (needs `pptxgenjs`: `npm install pptxgenjs` here, or `NODE_PATH`
pointing at a `node_modules` that has it), then validation, PDF and `render/slide-NN.jpg` when the pptx skill scripts
and LibreOffice are available.

Inputs in `assets/` (copied from `../results/` on 2026-11-23, so the numbers on the slides are traceable):

| File | Source |
| --- | --- |
| `camera_check.json` | `results/camera_check_20261123_165603` (real D456) |
| `intrinsics_report.json` | `results/intrinsics_combined3_20261123/intrinsics_20261123_172848` (75 real views) |
| `intrinsics_view.png` | `results/intrinsics_20261123_172424/view_21.png`, detected corners drawn, cropped |
| `board_sweep.json` | `results/tests/board_sweep_20261123_154732` (rendered images) |
| `mock_compare.json`, `mock_verify.json` | `results/tests/mock_e2e_20261123_160819` (lbr-stack mock + rendered camera) |
| `board_preview.png` | `board/charuco_A4_4x6_45mm_preview.png` |
| `iiwa7_render.png` | rendering of the lbr-stack iiwa 7 model (P6 lab-session deck) |
| `why_calibrate.json` | `slides/why_numbers.py` (error numbers at 1.05 m; simulation assumptions of the sorting worlds) |
| `move_demo_mock.json` | `demo_motion/results/tests/move_demo_20261124_122712.csv` (motion demo on lbr-stack mock hardware, 2 Hz subsample) |
| `principle_intrinsics.png`, `principle_depth.png`, `principle_handeye.png`, `principle_numbers.json` | `slides/make_principle_figs.py` (distortion map from the factory K, D of our D456) |
