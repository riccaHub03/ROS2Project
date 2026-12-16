#!/usr/bin/env python3
"""Offline test of scripts/intrinsics_check.py: synthetic hand-held views of the board, once with exact factory
intrinsics and once with factory intrinsics that are off (fx +6 px, cx -5 px). Expect 'factory' then 'own'.
  python3 tests/intrinsics_offline_test.py OUT_DIR"""
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calib import se3  # noqa: E402
from calib.board import BoardSpec  # noqa: E402
from calib.render import SynthCamera  # noqa: E402

out = Path(sys.argv[1])
spec = BoardSpec.load(ROOT / "config" / "board_A4_4x6_45mm.json")
cam = SynthCamera(spec)
rng = np.random.default_rng(3)
img_dir = out / "views"
img_dir.mkdir(parents=True, exist_ok=True)
k = 0
for z in (0.38, 0.48, 0.6):          # what the procedure asks for: 0.35-0.6 m, tilted 20-45 deg, image corners too
    for u in (0.22, 0.5, 0.78):
        for v in (0.25, 0.5, 0.75):
            axis = rng.normal(size=2)
            axis /= np.linalg.norm(axis)
            R = se3.rotvec_to_R(np.r_[axis, 0] * np.radians(rng.uniform(20, 45))) @ se3.rot_z(rng.uniform(-0.5, 0.5))
            ray = np.linalg.inv(cam.K) @ np.array([u * 1280, v * 720, 1.0])
            T = se3.make_T(R, ray / ray[2] * z - R @ spec.centre_m)
            cv2.imwrite(str(img_dir / f"v{k:02d}.png"), cv2.cvtColor(cam.render(T, rng=rng), cv2.COLOR_RGB2BGR))
            k += 1
results = {}
for name, dK in (("exact", np.zeros(4)), ("off", np.array([6.0, 0.0, -5.0, 0.0]))):
    K = cam.K.copy()
    K[0, 0] += dK[0]; K[1, 1] += dK[1]; K[0, 2] += dK[2]; K[1, 2] += dK[3]
    (img_dir / "info.json").write_text(json.dumps(dict(K=K.tolist(), D=cam.D.tolist(), size=[1280, 720])))
    env = dict(**__import__("os").environ, CALIB_RESULTS=str(out / name))
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "intrinsics_check.py"), "--images", str(img_dir)],
                       capture_output=True, text=True, env=env)
    print(f"--- factory {name}:")
    print("\n".join(ln for ln in r.stdout.splitlines() if ln.strip()))
    rep = json.loads(next((out / name).glob("intrinsics_*/report.json")).read_text())
    results[name] = rep["decision"]
print("decisions:", results, "->", "PASS" if results == {"exact": "factory", "off": "own"} else "FAIL")
