#!/usr/bin/env bash
# Open the three mirror terminals on the desktop in order: R (lbr-stack driver, domain 30), S (mirror window + twin),
# M (sim_to_real_mirror). Each window sources env.sh and logs to logs/live_<date>/{R_driver,S_view,M_mirror}.log.
# Afterwards start LBRServer on the smartPAD (AUT: press Start once; T1: hold the enabling switch + Start).
#   bash ~/medrob_iiwa_kit/scripts/open_mirror_windows.sh
T="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
L="$T/logs/live_$(date +%Y%m%d)"; mkdir -p "$L"
export DISPLAY=${DISPLAY:-:1}
if ss -ulpn 2>/dev/null | grep -q ":30200 "; then
  echo "UDP port 30200 is already in use: a driver is running. Stop it first (Ctrl-C in its terminal)."; exit 1
fi
if ! ip -4 -o addr show 2>/dev/null | grep -q " 192\.168\.10\.11/"; then
  echo "NOTE: no network port has 192.168.10.11, so the robot cannot reach this computer (run scripts/setup_network.sh)."
  echo "      Starting anyway: the twin and the window work without the robot."
fi
if ! command -v gnome-terminal >/dev/null; then
  echo "gnome-terminal not found. Open three terminals, run 'source $T/scripts/env.sh' in each, then in this order:"
  echo "  1) export ROS_DOMAIN_ID=30; ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7"
  echo "  2) ros2 run medrob_lab_demos mirror_view --start-twin"
  echo "  3) ros2 run medrob_lab_demos sim_to_real_mirror --sim-domain 87 --robot-domain 30 --ros-args --params-file $T/ros2_ws/src/medrob_lab_demos/config/mirror_safe.yaml"
  exit 1
fi
open() {   # open <title> <geometry> <log> <command>
  gnome-terminal --title="$1" --geometry="$2" -- bash -c "source '$T/scripts/env.sh'; $5 echo '== $1'; script -qfc \"$4\" '$L/$3.log'; exec bash"
}
open "R driver (domain 30)" 110x24+0+0 R_driver \
  "ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7" "export ROS_DOMAIN_ID=30;"
echo "R: driver starting ..."; sleep 7
open "S mirror window" 110x20+0+520 S_view "ros2 run medrob_lab_demos mirror_view --start-twin" ""
echo "S: window + twin starting ..."; sleep 12
open "M mirror node" 110x16+700+520 M_mirror \
  "ros2 run medrob_lab_demos sim_to_real_mirror --sim-domain 87 --robot-domain 30 --ros-args --params-file $T/ros2_ws/src/medrob_lab_demos/config/mirror_safe.yaml" ""
echo "M: mirror node starting. Now start LBRServer on the smartPAD. Logs: $L"
