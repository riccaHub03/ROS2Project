#!/usr/bin/env bash
# Rebuild the calibration deck: generate, validate, render PDF and slide images.
# Needs node + pptxgenjs (npm install in this folder, or NODE_PATH=<node_modules with pptxgenjs>),
# and for validation/rendering the pptx skill scripts and LibreOffice (skipped when missing).
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
skill=${PPTX_SKILL:-/home/siqin/.claude/skills/synced/af22043f-f6fb-49ff-8480-1880b4fe9d94_2e75dc57-b4a8-467f-9d7d-bf9e093c0af2/pptx}
py=${PPTX_PY:-/home/siqin/ros2_workspaces/humble/medical_semantic_instrument_sorting/.venv_cositools/bin/python}
deck=calibration_real_cell_iiwa_d456
cd "$here"
if [ -z "${NODE_PATH:-}" ] && [ ! -d node_modules/pptxgenjs ] && [ -d "$HOME/ros2_workspaces/teaching/medrob_lab_20261119/slides/node_modules/pptxgenjs" ]; then
  export NODE_PATH="$HOME/ros2_workspaces/teaching/medrob_lab_20261119/slides/node_modules"
fi
node build_deck.js
if [ -f "$skill/scripts/office/validate.py" ] && [ -x "$py" ]; then
  "$py" "$skill/scripts/office/validate.py" "$deck.pptx"
  "$py" "$skill/scripts/office/soffice.py" --headless --convert-to pdf "$deck.pptx" >/dev/null
  mkdir -p render
  rm -f render/slide-*.jpg
  pdftoppm -jpeg -r 80 "$deck.pdf" render/slide
  ls -1 "$here"/render/slide-*.jpg | wc -l
else
  echo "validation/rendering skipped (pptx skill or python not found)"
fi
