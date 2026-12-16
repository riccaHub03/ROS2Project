# Source me in every terminal of the calibration (bash):  source <this folder>/env.sh
# ROS 2 Humble + lbr-stack built for FRI 1.16 + a local Fast DDS profile.
_C="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
if [ -z "${LBR_WS:-}" ]; then
  if [ -f "$HOME/third_party/lbr-stack_humble_fri1.16/install/setup.bash" ]; then LBR_WS="$HOME/third_party/lbr-stack_humble_fri1.16"
  else LBR_WS="$HOME/third_party/lbr-stack_humble"; fi
fi
if [ -f "$LBR_WS/install/setup.bash" ]; then source "$LBR_WS/install/setup.bash"; else echo "WARN: no lbr-stack at $LBR_WS (camera steps still work)"; fi
# Camera frames are larger than Fast DDS's default shared-memory segment: without this profile most 1280x720 frames
# are lost. All processes (camera, driver, scripts) must use the same profile, so source this file everywhere.
export FASTRTPS_DEFAULT_PROFILES_FILE="$_C/config/fastdds_local_large_images.xml"
export ROS_LOCALHOST_ONLY=0
export CALIB_DIR="$_C"
unset _C
# OpenCV OpenCL buffers fail while the GPU is busy (findChessboardCornersSB); detection does not need it
export OPENCV_OPENCL_DEVICE=disabled
