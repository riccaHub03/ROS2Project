#!/usr/bin/env bash
# Mock-hardware check of the PyBullet -> iiwa mirror (no robot needed): PyBullet tutorial bringup in domain 87,
# lbr-stack mock in domain 77, the mirror between them, and a scripted driver. Results in results/mirror_mock_*.
# TWIN_PROJECT=<workbench project .json> runs the twin with that robot model (default: the built-in PyBullet iiwa).
set -o pipefail
T="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$T/results/mirror_mock_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
SIM_DOMAIN=87; ROBOT_DOMAIN=77   # every process sources env.sh: same DDS profile, traffic stays on this laptop
pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 4
  for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
}
trap cleanup EXIT
TWIN="${TWIN_PROJECT:-}"; echo "twin project: ${TWIN:-built-in}" > "$OUT/twin.txt"
setsid bash -c "source '$T/scripts/env.sh'; export ROS_DOMAIN_ID=$SIM_DOMAIN; [ -n '$TWIN' ] && export LBR_PYBULLET_PROJECT='$TWIN'; cd '$T/lbr_pybullet_ros' && exec ./scripts/run_demo.sh bringup" > "$OUT/sim.log" 2>&1 & pids+=($!)
setsid bash -c "source '$T/scripts/env.sh'; export ROS_DOMAIN_ID=$ROBOT_DOMAIN; exec ros2 launch lbr_bringup mock.launch.py model:=iiwa7 ctrl:=lbr_joint_position_command_controller" > "$OUT/mock.log" 2>&1 & pids+=($!)
sleep 8
setsid bash -c "source '$T/scripts/env.sh'; exec ros2 run medrob_lab_demos sim_to_real_mirror --sim-domain $SIM_DOMAIN --robot-domain $ROBOT_DOMAIN --ros-args --params-file '$T/ros2_ws/src/medrob_lab_demos/config/mirror_safe.yaml' -p log_path:='$OUT/mirror_log.csv'" > "$OUT/mirror.log" 2>&1 & pids+=($!)
source "$T/scripts/env.sh"
timeout 300 ros2 run medrob_lab_demos mirror_test_driver --sim-domain $SIM_DOMAIN --robot-domain $ROBOT_DOMAIN --report "$OUT/driver_report.json" 2>&1 | tee "$OUT/driver.log"
status=${PIPESTATUS[0]}
python3 "$T/scripts/analyze_mirror_log.py" "$OUT" || true
echo "results in $OUT (driver exit $status)"
exit $status
