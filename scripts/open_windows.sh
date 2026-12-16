#!/usr/bin/env bash
# Open the calibration terminals on the desktop, each with env.sh sourced; every window also logs to
# results/live_<date>/<name>.log.
#   scripts/open_windows.sh camera    # C: camera.sh   D: camera_check.py, then instrument_probe.py
#   scripts/open_windows.sh robot     # R: lbr-stack driver (start LBRServer on the smartPAD after it)
#   scripts/open_windows.sh shell     # D: an empty terminal for the next command (board_view, collect, solve, verify)
C="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG="$C/results/live_$(date +%Y%m%d)"; mkdir -p "$LOG"
export DISPLAY=${DISPLAY:-:1}
win() {   # win <title> <geometry> <log name> <command>
  gnome-terminal --title="$1" --geometry="$2" -- bash -c "cd '$C'; source env.sh; echo '== $1'; script -qfc \"$4\" '$LOG/$3.log'; exec bash"
}
case "${1:-camera}" in
  camera)
    win "C camera" 110x18+0+0 C_camera "scripts/camera.sh"
    sleep 8
    win "D camera check + instrument probe" 120x24+0+420 D_probe \
      "python3 scripts/camera_check.py && python3 scripts/instrument_probe.py"
    ;;
  robot)
    win "R driver" 110x18+760+0 R_driver \
      "ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7"
    ;;
  shell)
    gnome-terminal --title="D calibration" --geometry=120x24+0+420 -- bash -c "cd '$C'; source env.sh; exec bash"
    ;;
  *) echo "usage: $0 camera|robot|shell"; exit 1 ;;
esac
echo "logs in $LOG"
