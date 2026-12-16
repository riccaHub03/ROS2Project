#!/usr/bin/env python3
"""Make the printable ChArUco board (PDF at true scale) and its spec file.

Default: A4, 4 x 6 squares of 45 mm, ArUco 4X4_50 (chosen by tests/board_sweep.py for the D456 at 0.6-1.3 m).
  python3 scripts/make_board.py                 # -> board/charuco_A4_4x6_45mm.pdf + config/board_A4_4x6_45mm.json
  python3 scripts/make_board.py --paper A3      # A3, 5 x 7 squares of 50 mm
Print at 100 % ("actual size", no "fit to page"), then measure 4 squares with a ruler/caliper and pass the measured
square size to the scripts (--square-mm) if it differs from the nominal value by more than 0.2 mm.
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calib.board import BoardSpec, board_image  # noqa: E402

PRESETS = {"A4": BoardSpec(4, 6, 0.045, 0.034, "4X4_50", "A4"), "A3": BoardSpec(5, 7, 0.050, 0.037, "4X4_50", "A3")}
PAPER_MM = {"A4": (210, 297), "A3": (297, 420)}
DPI = 600


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--paper", choices=PRESETS, default="A4")
    a = ap.parse_args()
    spec = PRESETS[a.paper]
    name = f"{a.paper}_{spec.squares_x}x{spec.squares_y}_{spec.square_m * 1000:.0f}mm"
    px_per_m = DPI / 0.0254
    pw_mm, ph_mm = PAPER_MM[a.paper]
    W, H = int(round(pw_mm / 25.4 * DPI)), int(round(ph_mm / 25.4 * DPI))
    page = np.full((H, W), 255, np.uint8)
    b = board_image(spec, px_per_m)
    y0 = int(round((H - b.shape[0]) / 2 - 6 / 25.4 * DPI))      # board slightly above centre, text below
    x0 = (W - b.shape[1]) // 2
    page[y0:y0 + b.shape[0], x0:x0 + b.shape[1]] = b
    img = Image.fromarray(page)
    d = ImageDraw.Draw(img)
    # 100 mm scale bar under the board to check the print scale
    mm = DPI / 25.4
    yb = y0 + b.shape[0] + int(5 * mm)
    xb = (W - int(100 * mm)) // 2
    d.rectangle([xb, yb, xb + int(100 * mm), yb + int(1.0 * mm)], fill=0)
    for k in range(0, 101, 10):
        x = xb + int(k * mm)
        d.rectangle([x, yb - int(2 * mm), x + int(0.3 * mm), yb], fill=0)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", int(2.6 * mm))
    except OSError:
        font = ImageFont.load_default()
    text = (f"ChArUco {spec.squares_x}x{spec.squares_y}, square {spec.square_m * 1000:.0f} mm, marker "
            f"{spec.marker_m * 1000:.0f} mm, {spec.dictionary}. Bar above = 100 mm. Print at 100 %.")
    d.text((xb - int(20 * mm), yb + int(3 * mm)), text, fill=0, font=font)
    out_pdf = ROOT / "board" / f"charuco_{name}.pdf"
    out_png = ROOT / "board" / f"charuco_{name}_preview.png"
    out_pdf.parent.mkdir(exist_ok=True)
    img.save(out_pdf, "PDF", resolution=DPI)
    img.resize((W // 6, H // 6), Image.LANCZOS).save(out_png)
    spec_path = ROOT / "config" / f"board_{name}.json"
    spec.save(spec_path, note="square_m / marker_m are nominal; overwrite square_m with the measured print or pass "
                              "--square-mm to the scripts", pdf=str(out_pdf.relative_to(ROOT)))
    print(f"board PDF:  {out_pdf}\npreview:    {out_png}\nspec:       {spec_path}")
    print(f"printed board {spec.size_m[0] * 1000:.0f} x {spec.size_m[1] * 1000:.0f} mm on {a.paper} "
          f"({pw_mm} x {ph_mm} mm)")
    # self-check: the PNG preview must read back as the full board
    from calib.board import Detector
    det = Detector(spec)
    c, ids, _ = det.detect(cv2.resize(page, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA))
    print(f"read-back check: {len(ids)}/{spec.n_corners} corners")
    if len(ids) != spec.n_corners:
        sys.exit("board read-back failed")


if __name__ == "__main__":
    main()
