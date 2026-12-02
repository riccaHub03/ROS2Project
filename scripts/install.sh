#!/usr/bin/env bash
# One-time setup on Ubuntu 22.04 + ROS 2 Humble:
#   1. lbr-stack for FRI 1.16 (the lab controller's FRI version), cloned at the exact versions of the lab laptop;
#   2. the PyBullet twin (lbr_pybullet_ros);
#   3. this kit's ROS 2 package (medrob_lab_demos);
#   4. the robot model files with the paths of this computer.
# Usage:   bash scripts/install.sh            (re-running it is safe: finished steps are rebuilt, nothing is deleted)
#          JOBS=2 bash scripts/install.sh     (fewer parallel compile jobs on a small laptop; default 4)
#          SKIP_ROSDEP=1 bash scripts/install.sh   (skip the rosdep check when the dependencies are known to be installed)
set -eo pipefail
K="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
JOBS="${JOBS:-4}"
step() { printf '\n==== %s\n' "$*"; }

step "0/5 checks"
[ -f /opt/ros/humble/setup.bash ] || { echo "ROS 2 Humble is not installed (/opt/ros/humble). This kit needs Ubuntu 22.04 + ros-humble-desktop."; exit 1; }
source /opt/ros/humble/setup.bash
missing=()
for p in ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro ros-humble-kdl-parser \
         python3-pyqt5 python3-numpy python3-yaml python3-colcon-common-extensions python3-rosdep python3-pip git; do
  dpkg -s "$p" >/dev/null 2>&1 || missing+=("$p")
done
if [ ${#missing[@]} -gt 0 ]; then
  echo "Missing system packages. Install them, then run this script again:"
  echo "  sudo apt update && sudo apt install -y ${missing[*]}"
  exit 1
fi
if ! /usr/bin/python3 -c "import pybullet" 2>/dev/null; then
  echo "installing PyBullet for the system Python (user site)"
  /usr/bin/python3 -m pip install --user -r "$K/lbr_pybullet_ros/requirements.txt"
fi
/usr/bin/python3 -c "import pybullet, numpy; from PyQt5 import QtWidgets" || { echo "Python modules missing (pybullet, numpy, PyQt5)"; exit 1; }

step "1/5 lbr-stack for FRI 1.16 -> $K/lbr_stack"
mkdir -p "$K/lbr_stack/src"
clone() {   # clone <url> <dir> <commit or tag>
  if [ ! -d "$K/lbr_stack/src/$2/.git" ]; then git clone --quiet "$1" "$K/lbr_stack/src/$2"; fi
  (cd "$K/lbr_stack/src/$2" && git fetch --quiet --tags origin && git -c advice.detachedHead=false checkout --quiet "$3")
  echo "  $2 at $(cd "$K/lbr_stack/src/$2" && git describe --tags --always)"
}
clone https://github.com/lbr-stack/fri.git fri 1995140f591e0e8be6010c28b896f1c72ac9e18c                       # branch fri-1.16
clone https://github.com/lbr-stack/lbr_fri_idl.git lbr_fri_idl e422bff2b3d70ec47853145b35645980df623a60       # branch fri-1
clone https://github.com/lbr-stack/lbr_fri_ros2_stack.git lbr_fri_ros2_stack humble-v2.2.3
# Same driver configuration as the lab laptop that moves the robot: FRI client SDK 1.16 (the file in the tag says 1.15)
SYS_CFG="$K/lbr_stack/src/lbr_fri_ros2_stack/lbr_description/ros2_control/lbr_system_config.yaml"
sed -i 's/^\(    minor_version:\) 15$/\1 16/' "$SYS_CFG"
grep -q "^    minor_version: 16$" "$SYS_CFG" || { echo "could not set the FRI version in $SYS_CFG"; exit 1; }
echo "  driver configuration: FRI client SDK 1.16, port 30200"
# Gazebo and the MoveIt extras are only needed by lbr-stack's simulation and MoveIt demos, not by these tools
SKIP_KEYS="gz_ros2_control ros_gz_sim ros_gz_bridge moveit_planners moveit_planners_chomp moveit_setup_assistant"
cd "$K/lbr_stack"
if [ -z "${SKIP_ROSDEP:-}" ] && ! rosdep check --from-paths src --ignore-src -r --skip-keys "$SKIP_KEYS" >/dev/null 2>&1; then
  echo "rosdep reports missing dependencies of lbr-stack (or rosdep is not initialised). Run, then this script again:"
  echo "  sudo rosdep init        # only if it was never done on this computer"
  echo "  rosdep update"
  echo "  rosdep install --from-paths $K/lbr_stack/src --ignore-src -r -y --skip-keys \"$SKIP_KEYS\""
  exit 1
fi
MAKEFLAGS="-j$JOBS" colcon build --symlink-install --parallel-workers "$JOBS" --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --event-handlers console_cohesion+ 2>&1 | grep -E "^(Starting|Finished|Failed|Summary)|ERROR|error:" || true
[ -f "$K/lbr_stack/install/lbr_bringup/share/lbr_bringup/package.xml" ] || { echo "lbr-stack build failed: see $K/lbr_stack/log/latest_build"; exit 1; }

step "2/5 PyBullet twin -> $K/lbr_pybullet_ros"
cd "$K/lbr_pybullet_ros"
bash scripts/setup.sh 2>&1 | tail -3

step "3/5 kit workspace -> $K/ros2_ws"
source "$K/lbr_stack/install/setup.bash"
cd "$K/ros2_ws"
colcon build --symlink-install 2>&1 | tail -3

step "4/5 robot model files for this computer"
source "$K/scripts/env.sh"
/usr/bin/python3 "$K/scripts/configure_assets.py"

step "5/5 done"
cat <<MSG
Every terminal:   source $K/scripts/env.sh
Offline test:     bash $K/scripts/test_twin_program_mock.sh     (no robot: mock hardware + twin + mirror)
Read next:        $K/README.md, sections 3 (network) and 4 (start the robot)
MSG
