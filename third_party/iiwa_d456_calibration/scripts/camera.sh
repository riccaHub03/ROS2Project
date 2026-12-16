#!/usr/bin/env bash
# Start the D456 for calibration (or for the sorting pipeline) through realsense2_camera.
#   scripts/camera.sh           # calibration: colour 1280x720@15, depth 848x480@15 aligned to colour, high-accuracy preset
#   scripts/camera.sh work      # sorting pipeline: colour 1280x720@15, depth 848x480@15, high-density preset
#   scripts/camera.sh usb2      # camera on a USB 2 link: colour 1280x720@15 only (depth stalls on USB 2);
#                               # enough for the hand-eye calibration (the depth-bias check is then skipped)
# Topics: /camera/camera/color/image_raw, /camera/camera/aligned_depth_to_color/image_raw, ..., TF camera_link -> optical frames.
# The extrinsic calibration does not depend on the resolution (same colour sensor), so both profiles share it.
set -eo pipefail
C="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$C/env.sh"
MODE="${1:-calib}"
case "$MODE" in
  calib) PRESET=3; DEPTH=true ;;   # 3 = High Accuracy: fewer but more reliable depth pixels (board depth check)
  work)  PRESET=4; DEPTH=true ;;   # 4 = High Density: more fill on instruments
  usb2)  PRESET=3; DEPTH=false ;;
  *) echo "usage: $0 [calib|work|usb2]"; exit 2 ;;
esac
echo "== RealSense devices =="
rs-enumerate-devices -s 2>/dev/null || echo "(rs-enumerate-devices failed: is the camera plugged in?)"
exec ros2 run realsense2_camera realsense2_camera_node --ros-args -r __ns:=/camera -r __node:=camera \
  -p enable_color:=true -p enable_depth:=$DEPTH -p enable_infra1:=false -p enable_infra2:=false \
  -p rgb_camera.color_profile:=1280x720x15 -p depth_module.depth_profile:=848x480x15 \
  -p align_depth.enable:=$DEPTH -p enable_sync:=$DEPTH -p pointcloud.enable:=false \
  -p depth_module.visual_preset:=$PRESET -p publish_tf:=true -p enable_gyro:=false -p enable_accel:=false
