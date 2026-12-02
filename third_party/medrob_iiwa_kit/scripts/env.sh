# Source me in every terminal (bash):   source ~/medrob_iiwa_kit/scripts/env.sh
# ROS 2 Humble + lbr-stack for FRI 1.16 (built by scripts/install.sh) + this kit's workspace + a local Fast DDS profile.
_K="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
LBR_WS="${LBR_WS:-$_K/lbr_stack}"
if [ -f "$LBR_WS/install/setup.bash" ]; then source "$LBR_WS/install/setup.bash"
else echo "WARN: no lbr-stack build at $LBR_WS (run scripts/install.sh, or set LBR_WS to your own FRI 1.16 build)"; fi
if [ -f "$_K/ros2_ws/install/local_setup.bash" ]; then source "$_K/ros2_ws/install/local_setup.bash"
else echo "WARN: the kit's workspace is not built (run scripts/install.sh)"; fi
export MEDROB_KIT="$_K"
export LBR_PYBULLET_WS="$_K/lbr_pybullet_ros"
# DDS stays on this computer: shared memory (16 MB segments) + UDP on 127.0.0.1 only. ROS_LOCALHOST_ONLY must be 0
# with this profile. FRI itself is plain UDP to the robot and is not affected. Every terminal of these tools must
# source this file, or the nodes will not see each other. To talk to ROS nodes on another computer, do not source it
# (unset FASTRTPS_DEFAULT_PROFILES_FILE).
export FASTRTPS_DEFAULT_PROFILES_FILE="$_K/config/fastdds_local_large_images.xml"
export ROS_LOCALHOST_ONLY=0
unset _K
