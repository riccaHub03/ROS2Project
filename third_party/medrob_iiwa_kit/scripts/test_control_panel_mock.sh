#!/usr/bin/env bash
# Mock-hardware check of the mirror window's control tabs (no robot): twin in domain 88, lbr-stack mock in domain 78,
# sim_to_real_mirror between them (logging), then scripts/control_panel_harness.py drives the tabs offscreen.
set -o pipefail
T="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$T/results/control_panel_mock_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
SIM=88; ROB=78; PROJ="$T/twin/iiwa7_twin_project.json"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 4; for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done; }
trap cleanup EXIT
setsid bash -c "source '$T/scripts/env.sh'; export ROS_DOMAIN_ID=$SIM LBR_PYBULLET_PROJECT='$PROJ'; cd '$T/lbr_pybullet_ros' && exec ./scripts/run_demo.sh bringup" > "$OUT/sim.log" 2>&1 & pids+=($!)
setsid bash -c "source '$T/scripts/env.sh'; export ROS_DOMAIN_ID=$ROB; exec ros2 launch lbr_bringup mock.launch.py model:=iiwa7 ctrl:=lbr_joint_position_command_controller" > "$OUT/mock.log" 2>&1 & pids+=($!)
sleep 10
setsid bash -c "source '$T/scripts/env.sh'; exec ros2 run medrob_lab_demos sim_to_real_mirror --sim-domain $SIM --robot-domain $ROB --ros-args --params-file '$T/ros2_ws/src/medrob_lab_demos/config/mirror_safe.yaml' -p log_path:='$OUT/mirror_log.csv'" > "$OUT/mirror.log" 2>&1 & pids+=($!)
source "$T/scripts/env.sh"
sleep 4
QT_QPA_PLATFORM=offscreen timeout 400 python3 "$T/scripts/control_panel_harness.py" --sim-domain $SIM --robot-domain $ROB --out "$OUT" 2>&1 | grep -v "b3Warning\|inertial\|^iiwa7_link_ee\|argv\|pybullet build\|ven = \|Renderer\|Version\|Vendor"
echo "results in $OUT"
