#!/usr/bin/env python3
"""Write the hand-eye result as readable homogeneous transforms (used by the wizard after solving).
  python3 scripts/wizard_result.py SOLVE_DIR/handeye.json OUT.txt
OUT.txt (Chinese headings): T_base_camera = pose of the camera colour optical frame in lbr_link_0 (p_base = T p_camera),
its inverse, the same for ROS camera_link, translation / quaternion / roll-pitch-yaw, and T_flange_board."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np


def mat_lines(T: np.ndarray, indent: str = "    ") -> list[str]:
    return [indent + "[" + "  ".join(f"{v:+.6f}" for v in row) + "]" for row in T]


def rpy_deg(R: np.ndarray) -> tuple[float, float, float]:
    """Fixed-axis roll (x), pitch (y), yaw (z): R = Rz(yaw) Ry(pitch) Rx(roll) (ROS convention)."""
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def quat_xyzw(R: np.ndarray) -> list[float]:
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    x = math.copysign(math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0, R[1, 0] - R[0, 1])
    return [x, y, z, w]


def describe(T: np.ndarray) -> list[str]:
    t, R = T[:3, 3], T[:3, :3]
    r, p, y = rpy_deg(R)
    q = quat_xyzw(R)
    return [f"    平移 (m)：x {t[0]:+.4f}  y {t[1]:+.4f}  z {t[2]:+.4f}（离原点 {np.linalg.norm(t):.3f} m）",
            f"    四元数 (x y z w)：{q[0]:+.6f} {q[1]:+.6f} {q[2]:+.6f} {q[3]:+.6f}",
            f"    roll / pitch / yaw（度，绕固定轴 x、y、z）：{r:+.2f}  {p:+.2f}  {y:+.2f}"]


def inverse(T: np.ndarray) -> np.ndarray:
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    src, out = Path(sys.argv[1]), Path(sys.argv[2])
    d = json.loads(src.read_text())
    T_bc = np.array(d["T_base_color_optical"]["matrix"], float)
    T_bl = np.array(d["T_base_camera_link"]["matrix"], float) if d.get("T_base_camera_link") else None
    T_fb = np.array(d["T_flange_board"]["matrix"], float)
    m = d.get("metrics", {})
    loo = m.get("leave_one_out") or {}
    L = [f"手眼标定结果（眼在手外：相机固定，标定板在法兰上）  求解时间 {d.get('created', '?')}  判定 {d.get('verdict', '?')}",
         f"来源：{src}",
         "",
         "【主结果】相机在机器人基座下的位姿  T_base_camera（4×4 齐次变换）",
         f"    基座坐标系 {d.get('base_frame', 'lbr_link_0')}；相机坐标系 {d.get('camera_frame', 'camera_color_optical_frame')}"
         "（彩色相机光学坐标系：x 向右、y 向下、z 沿光轴向前）",
         "    用法：p_base = T_base_camera · p_camera（相机坐标系里的点，乘它得到基座坐标）",
         *mat_lines(T_bc),
         *describe(T_bc),
         "",
         "【反过来】基座在相机下  T_camera_base = T_base_camera 的逆（p_camera = T_camera_base · p_base）",
         *mat_lines(inverse(T_bc)),
         ""]
    if T_bl is not None:
        L += ["【ROS 用】基座到 camera_link（realsense2_camera 的 camera_link：x 向前、y 向左、z 向上）  T_base_camera_link",
              *mat_lines(T_bl),
              *describe(T_bl),
              f"    发布成 TF：bash {src.parent / 'static_tf.sh'}",
              ""]
    L += ["【附带】标定板在法兰下  T_flange_board（只用于检查，之后的实验用不到）",
          *mat_lines(T_fb),
          "",
          "【质量】" + f"样本 {m.get('samples_used', '?')}/{m.get('samples_total', '?')}，像素 RMS {m.get('rms_px', float('nan')):.3f} px，"
          f"留一法板中心误差中位 {loo.get('board_centre_mm_median', float('nan')):.2f} mm、最大 {loo.get('board_centre_mm_max', float('nan')):.2f} mm",
          f"完整数据：{src}"]
    out.write_text("\n".join(L) + "\n")
    print("\n".join(L[:12]))
    print(f"（完整内容：{out}）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
