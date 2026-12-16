#!/usr/bin/env bash
# One command for the hover demo on the real cell: talk to the robot, the flange goes above the object you mean.
#   bash demo_hover/hover_oneclick.sh              # look and plan only: nothing moves, no robot driver needed
#   bash demo_hover/hover_oneclick.sh --aut        # robot in AUT: every move asks for y and counts down 3 s
#   bash demo_hover/hover_oneclick.sh --t1         # robot in T1: every move asks for y (hold the enabling switch)
#   ... --no-chat                                  # fixed commands only (抓取剪刀 2, up, back, home), no LLM
# Anything else is passed on to hover_cli.py, e.g. --pick-roi (redraw the workspace box), --no-board (plate taken
# off the flange), --clearance 0.10.
# It opens what is missing: window L (the LLM of the dialogue), window S (D456 + SAM3) and, with --aut / --t1,
# window R (lbr-stack driver). Order: L before S, because the LLM needs the GPU memory while it loads. Run it in
# your own terminal: the question before every move is answered there.
set -o pipefail
C="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$C" && source env.sh >/dev/null
export DISPLAY=${DISPLAY:-:1}
MODE=dry; CHAT=1; PASS=()
for a in "$@"; do
  case "$a" in
    --aut) MODE=aut ;;
    --t1) MODE=t1 ;;
    --no-chat) CHAT=0 ;;
    *) PASS+=("$a") ;;
  esac
done
[ -f config/handeye_current.json ] || { echo "no config/handeye_current.json: do the hand-eye calibration first"; exit 1; }
LOG="$C/results/live_$(date +%Y%m%d)"; mkdir -p "$LOG"

# ---- LLM of the dialogue (window L), before the camera + SAM3
llm_id() { curl -s -m 1 http://127.0.0.1:11434/v1/models 2>/dev/null | grep -o '"id":"[^"]*"' | head -n 1 | cut -d'"' -f4; }
if [ "$CHAT" = 1 ]; then
  ID="$(llm_id)"
  if [ -n "$ID" ]; then
    echo "LLM: already running ($ID)"
  else
    SIZE=big
    FREE=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits 2>/dev/null | head -n 1)
    if pgrep -f "sam3_mask_[n]ode" >/dev/null && [ "${FREE:-0}" -lt 9000 ]; then
      echo "The dialogue LLM (Qwen3-4B) needs about 8.5 GB of GPU memory while it loads; only ${FREE} MB are free"
      echo "because the camera + SAM3 window is already running. It has to start after the LLM."
      echo "  Enter = stop camera + SAM3 now and start them again after the LLM (about 1.5 min without camera)"
      echo "  s     = keep them and use the small Qwen3-1.7B (fits, but understands much less)"
      echo "  n     = no dialogue, fixed commands only"
      read -r -p "  choice: " ans
      case "$ans" in
        s|S) SIZE=small ;;
        n|N) CHAT=0 ;;
        *) SP=$(pgrep -f "ros2 launch medrob_lab_demos d456_[s]am3" | head -n 1)
           if [ -n "$SP" ]; then
             kill -INT -- "-$(ps -o pgid= -p "$SP" | tr -d ' ')" 2>/dev/null
             for _ in $(seq 1 40); do pgrep -f "sam3_mask_[n]ode|realsense2_camera_[n]ode" >/dev/null || break; sleep 1; done
           fi
           if pgrep -f "sam3_mask_[n]ode|realsense2_camera_[n]ode" >/dev/null; then
             echo "camera + SAM3 did not stop: press Ctrl-C in window S, then run this again"; exit 1
           fi
           echo "camera + SAM3 stopped" ;;
      esac
    fi
    if [ "$CHAT" = 1 ]; then
      LLOG="$LOG/L_llm_server_$(date +%H%M%S).log"
      echo "opening window L: LLM server ($SIZE), loading takes about 1 min"
      gnome-terminal --title="L LLM server ($SIZE)" --geometry=110x12+0+330 -- bash -c \
        "script -qfc 'bash $C/demo_hover/llm_server.sh $SIZE' '$LLOG'; exec bash"
      for i in $(seq 1 200); do
        [ -n "$(llm_id)" ] && break
        if grep -aqE "OutOfMemory|Engine core initialization failed|Traceback" "$LLOG" 2>/dev/null; then
          echo "the LLM server failed to start (see window L / $LLOG): going on WITHOUT dialogue"; CHAT=0; break
        fi
        [ $((i % 20)) -eq 0 ] && echo "  [$i s] the LLM is loading"
        sleep 1
      done
      if [ "$CHAT" = 1 ] && [ -z "$(llm_id)" ]; then echo "the LLM did not answer within 200 s: going on WITHOUT dialogue"; CHAT=0; fi
      [ "$CHAT" = 1 ] && echo "LLM ready: $(llm_id)"
    fi
  fi
fi

# ---- camera + SAM3 (window S). The launch file starts the camera itself, so a camera-only window must go first.
if pgrep -f "sam3_mask_[n]ode" >/dev/null; then
  echo "camera + SAM3: already running"
else
  if pgrep -f "realsense2_camera_[n]ode" >/dev/null; then
    echo "A camera node without SAM3 is running (window C of the calibration?). Close it (Ctrl-C there), then run"
    echo "this again: the SAM3 launch file starts the camera itself."
    exit 1
  fi
  DEV=${SAM3_DEVICE:-cuda}
  echo "opening window S: D456 (1280x720, high-density depth) + SAM3 on $DEV (the model takes about 30 s to load)"
  gnome-terminal --title="S camera + SAM3" --geometry=110x16+0+0 -- bash -c "source ~/medrob_students/scripts/env.sh; \
    script -qfc 'ros2 launch medrob_lab_demos d456_sam3.launch.py color_profile:=1280x720x15 device:=$DEV' \
    '$LOG/S_camera_sam3_$(date +%H%M%S).log'; exec bash"
fi

# ---- robot driver (window R), only when the robot is to move
ARGS=()
case "$MODE" in
  dry)
    # joint pose of the robot during the recordings of 2026-12-03 (used only if no driver is running)
    ARGS+=(--dry-run --assume-q 56.09 46.12 -5.49 -72.55 6.17 59.50 90.17) ;;
  aut|t1)
    [ "$MODE" = aut ] && ARGS+=(--aut)
    RLOG="$LOG/R_driver.log"
    if ! pgrep -f "lbr_bringup hardware[.]launch[.]py" >/dev/null; then
      [ -f "$RLOG" ] && mv "$RLOG" "$LOG/R_driver_old_$(date +%H%M%S).log"
      echo "opening window R: lbr-stack driver"
      scripts/open_windows.sh robot >/dev/null
      echo "  do NOT start LBRServer yet: waiting for the driver to listen ..."
    else
      echo "robot driver: already running, checking its connection ..."
    fi
    # Order that works: driver listening first ("Awaiting robot heartbeat"), LBRServer second; the controllers load
    # only after LBRServer has connected. An LBRServer that was started earlier may give up just as the driver
    # joins (2026-12-03 18:40: session open for 0.6 s, then IDLE; after that the driver hears nothing any more).
    t0=$SECONDS; said=""; asked=""
    while :; do
      txt="$(sed 's/\x1b\[[0-9;]*m//g' "$RLOG" 2>/dev/null | tr -d '\r')"
      if grep -qE "left COMMANDING_ACTIVE|session state idle" <<<"$txt"; then
        echo "  the robot closed the FRI session (LBRServer ended, timed out or was started before the driver)."
        echo "  This driver hears nothing any more. Do this, in this order:"
        echo "    1. window R: Ctrl-C"
        echo "    2. smartPAD: acknowledge the messages; make sure LBRServer is not running (stop / deselect it)"
        echo "    3. run this script again and start LBRServer only when it says NOW"
        exit 1
      fi
      if [ -z "$asked" ] && grep -q "Awaiting robot heartbeat" <<<"$txt"; then
        echo "  NOW start LBRServer on the smartPAD (AUT, remote IP 192.168.10.11, joint position control)."
        asked=1; t0=$SECONDS
      fi
      if grep -q "Configured and activated lbr_joint_position_command_controller" <<<"$txt"; then
        echo "  robot connected, joint position controller active"; break
      fi
      if grep -qE "process has died|user interrupted|Script done" <<<"$txt"; then
        echo "  the driver in window R has stopped (see $RLOG). Run this again."; exit 1
      fi
      if grep -q "Robot connected" <<<"$txt"; then now="robot connected, loading the controllers"
      elif [ -n "$asked" ]; then now="the driver is listening: no FRI packet from the robot yet"
      else now="the driver is starting"; fi
      w=$((SECONDS - t0))
      if [ "$now" != "$said" ] || [ $((w % 15)) -eq 0 ]; then echo "  [$w s] $now"; said="$now"; fi
      if [ -n "$asked" ] && [ $w -eq 45 ] && ! grep -q "Robot connected" <<<"$txt"; then
        echo "  still nothing from the robot. On the smartPAD: read the message window; acknowledge the errors;"
        echo "  key switch AUT; E-stop released; deselect and reselect the application LBRServer, then start it."
      fi
      sleep 1
    done ;;
esac

# ---- workspace box for SAM3: the region drawn for the recordings of 2026-12-03, unless one is saved already
if [ ! -f config/hover_roi.json ] && [[ ! " ${PASS[*]} " =~ " --pick-roi " ]] && [[ ! " ${PASS[*]} " =~ " --roi " ]]; then
  ARGS+=(--roi 493 116 603 576)
  echo "workspace box: 493 116 603 576 (the region of the 2026-12-03 recordings); --pick-roi to draw another"
fi

[ "$CHAT" = 1 ] && ARGS+=(--chat)
ARGS+=(--startup-timeout 150)   # SAM3 may still be loading after a restart
exec python3 demo_hover/hover_cli.py --robot-domain 0 --camera-domain 0 "${ARGS[@]}" "${PASS[@]}"
