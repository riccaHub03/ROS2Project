#!/usr/bin/env python3
"""Write the robot model files with the paths of this computer (run by install.sh; safe to re-run).

PyBullet does not resolve package:// URIs and the twin resolves relative paths against the working directory, so the
twin's URDF and project file need absolute paths. The mock URDF needs the path of lbr-stack's controller config.
Templates (*.in) contain @LBR_DESCRIPTION_SHARE@ and @KIT@."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

KIT = Path(__file__).resolve().parents[1]
share = get_package_share_directory("lbr_description")
for template in (KIT / "twin" / "iiwa7_lbr_stack.urdf.in", KIT / "twin" / "iiwa7_twin_project.json.in",
                 KIT / "config" / "iiwa7_mock_with_fri_state.urdf.in"):
    out = template.with_suffix("")
    text = template.read_text().replace("@LBR_DESCRIPTION_SHARE@", share).replace("@KIT@", str(KIT))
    out.write_text(text)
    print(f"  wrote {out.relative_to(KIT)}")
meshes = Path(share) / "meshes" / "iiwa7"
print(f"  lbr_description meshes: {meshes} ({'found' if meshes.is_dir() else 'MISSING'})")
