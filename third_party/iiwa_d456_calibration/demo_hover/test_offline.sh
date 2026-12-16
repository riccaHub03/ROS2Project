#!/usr/bin/env bash
# Offline end-to-end test of hover_cli (no robot, no camera), everything in one isolated ROS domain:
#   recorded D456 clip -> sam3_mask_node (CPU by default) | lbr-stack mock hardware (joint-position controller)
#   invented hand-eye (make_test_handeye.py) -> hover_cli with typed commands.
#   bash demo_hover/test_offline.sh [clip dir] [domain]
# With the real calibration instead of the invented one (the clip must come from the same camera mount):
#   CALIB=config/handeye_current.json START_Q="56.1 46.1 -5.5 -72.6 6.2 59.5 90.2" bash demo_hover/test_offline.sh
# Other knobs: ROI, SAM3_DEVICE, CAM_CLEAR, COMMANDS (\n-separated), EXTRA (more hover_cli arguments).
set -o pipefail
C="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# default: a 2026-11-24 recording of the cell (four instruments on the green cloth, robot base at the lower right)
CLIP=${1:-$HOME/ros2_workspaces/humble/medical_semantic_instrument_sorting/runs/oneshot_qual_worklog/real_cell_20261124/clips/cell_02}
BASE_PX=${BASE_PX:-"1160 640"}; TOWARD_PX=${TOWARD_PX:-"740 400"}
ROI=${ROI:-"530 210 450 400"}   # the green cloth in the 1280x720 image
DOM=${2:-84}
# SAM3 on the CPU by default: the GPU is shared with other work on this laptop (SAM3_DEVICE=cuda to change)
SAM3_DEVICE=${SAM3_DEVICE:-cpu}; INFER_HZ=$([ "$SAM3_DEVICE" = cpu ] && echo 0.3 || echo 3.0)
MASKS=$([ "$SAM3_DEVICE" = cpu ] && echo 1 || echo 3)
OUT="$C/results/tests/hover_offline_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 4; for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done; }
trap cleanup EXIT
setsid bash -c "source ~/medrob_students/scripts/env.sh; export ROS_DOMAIN_ID=$DOM; exec ros2 launch medrob_lab_demos d456_sam3.launch.py replay:=true clip_dir:='$CLIP' replay_scale:=1.0 prompt:=tweezers device:=$SAM3_DEVICE infer_hz:=$INFER_HZ sam3_input_hz:=$INFER_HZ" > "$OUT/sam3_replay.log" 2>&1 & pids+=($!)
setsid bash -c "cd '$C'; source env.sh; export ROS_DOMAIN_ID=$DOM; exec ros2 launch lbr_bringup mock.launch.py model:=iiwa7 ctrl:=lbr_joint_position_command_controller" > "$OUT/mock.log" 2>&1 & pids+=($!)
cd "$C"; source env.sh >/dev/null; export ROS_DOMAIN_ID=$DOM
if [ -n "${CALIB:-}" ]; then
  USE_CALIB="$(realpath "$CALIB")"; echo "hand-eye: $USE_CALIB (given)" | tee "$OUT/handeye.txt"
else
  USE_CALIB="$OUT/handeye_INVENTED.json"
  python3 demo_hover/make_test_handeye.py "$CLIP" "$USE_CALIB" --base-px $BASE_PX --toward-px $TOWARD_PX | tee "$OUT/handeye.txt" || exit 1
fi
export START_Q=${START_Q:-"56.2 24.6 -8.7 -90.7 36.3 -2.2 -101.8"}
# the mock starts at zero; put it where the real robot stood on 2026-11-24 (A6 near the wrist singularity)
python3 - <<'EOF' 2>&1 | tee "$OUT/mock_start.txt"
import os, sys, time, numpy as np
sys.path.insert(0, ".")
from calib.rosio import Ros, RobotLink
from calib.kin import Chain
from calib.plan import move_duration
ros = Ros("hover_test_start"); rob = RobotLink(ros)
t0 = time.monotonic()
while not rob.fresh() and time.monotonic() - t0 < 30: time.sleep(0.2)
q0, _ = rob.joint_state(); print("mock start q (deg):", np.degrees(q0).round(1).tolist())
qs = np.radians([float(v) for v in os.environ["START_Q"].split()])
rob.start(); ok, msg = rob.move_to(qs, 8.0, settle=0.5); rob.stop()   # slow: the mock lags when the CPU is busy
q1, _ = rob.joint_state(); print("moved to the real pose:", ok, msg, np.degrees(q1).round(1).tolist())
ros.close()
EOF
echo "== hover_cli"
printf "${COMMANDS:-grasp forceps\\nback\\n抓取手术器械 3\\nup\\n抓取钳子 2\\nback\\n抓取那个东西\\nq\\n}" > "$OUT/commands.txt"
# own process group, so that the cleanup also stops it when this script is interrupted
setsid bash -c "cd '$C'; source env.sh >/dev/null; export ROS_DOMAIN_ID=$DOM; exec timeout 1500 python3 -u demo_hover/hover_cli.py \
    --robot-domain $DOM --camera-domain $DOM --yes --no-llm --masks $MASKS --detect-timeout 150 --startup-timeout 300 \
    --calib '$USE_CALIB' --out '$OUT' --roi $ROI --roi-file '$OUT/roi.json' --camera-clearance ${CAM_CLEAR:-0.15} ${EXTRA:-} --vmax-joint 0.6 --vmax-point 0.3 --vmax-approach 0.15 \
    < '$OUT/commands.txt'" > "$OUT/hover_cli.log" 2>&1 & pids+=($!)
tail -f "$OUT/hover_cli.log" --pid=$! &
wait "${pids[-1]}"
sleep 1
echo "results in $OUT"
