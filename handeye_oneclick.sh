#!/usr/bin/env bash
# One click for the eye-to-hand calibration of the real cell (iiwa 7 + fixed RealSense + 5x7 21 mm chessboard on the
# flange; one person, AUT). Opens the step-by-step wizard (scripts/handeye_wizard.sh) in its own terminal window "H";
# the wizard opens the camera (C), driver (R), board view (D) and Cartesian jog (J) windows itself when they are needed.
# Everything of the day goes to results/handeye_day_<YYYYMMDD>/ (wizard_<time>.log = the whole wizard session).
#   bash handeye_oneclick.sh              # from step 0
#   bash handeye_oneclick.sh --from 5     # continue at step 5 (same day folder; earlier results kept)
#   bash handeye_oneclick.sh --here       # run the wizard in this terminal instead of a new window
#   bash handeye_oneclick.sh --mock       # rehearsal: lbr-stack mock + fake camera, ROS domain 78, results/tests/
#   bash handeye_oneclick.sh --day DIR    # use another day folder (e.g. to continue yesterday's run)
C="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FROM=0; HERE=0; MOCK=0; DAY=""
while [ $# -gt 0 ]; do
  case "$1" in
    --from) FROM="$2"; shift 2 ;;
    --here) HERE=1; shift ;;
    --mock) MOCK=1; shift ;;
    --day) DAY="$2"; shift 2 ;;
    *) sed -n '2,12p' "$0"; exit 2 ;;
  esac
done
[[ "$FROM" =~ ^([0-9]|1[01])$ ]] || { echo "--from takes a step number 0-11"; exit 2; }
if [ -z "$DAY" ]; then
  if [ "$MOCK" = 1 ]; then DAY="$C/results/tests/wizard_mock_$(date +%Y%m%d_%H%M%S)"
  else DAY="$C/results/handeye_day_$(date +%Y%m%d)"; fi
fi
mkdir -p "$DAY"; DAY="$(cd "$DAY" && pwd)"
LOG="$DAY/wizard_$(date +%H%M%S).log"
ARGS="--day '$DAY' --from $FROM"; [ "$MOCK" = 1 ] && ARGS="$ARGS --mock"
CMD="bash '$C/scripts/handeye_wizard.sh' $ARGS"
if [ "$HERE" = 1 ]; then
  exec script -qfc "$CMD" "$LOG"
fi
export DISPLAY="${DISPLAY:-:1}"
gnome-terminal --title="H 手眼标定向导" --geometry=130x40+380+60 -- bash -c \
  "script -qfc \"$CMD\" '$LOG'; echo; read -r -p '向导结束了，按回车关闭这个窗口' _"
echo "手眼标定向导已经在新窗口 \"H 手眼标定向导\" 里打开"
echo "  这次的文件夹：$DAY"
echo "  向导日志：    $LOG"
