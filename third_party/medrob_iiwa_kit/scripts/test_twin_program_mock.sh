#!/usr/bin/env bash
# Mock-hardware check of the twin programs (no robot): twin (iiwa7 twin project) in domain 88, lbr-stack mock in
# domain 78, the mirror between them (logging), arm, then run programs with twin_program and analyse the robot's
# TCP path from the mirror log. Results in results/twin_program_mock_<time>/.
set -o pipefail
T="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$T/results/twin_program_mock_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
SIM=88; ROB=78; PROJ="$T/twin/iiwa7_twin_project.json"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 4; for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done; }
trap cleanup EXIT
setsid bash -c "source '$T/scripts/env.sh'; export ROS_DOMAIN_ID=$SIM LBR_PYBULLET_PROJECT='$PROJ'; cd '$T/lbr_pybullet_ros' && exec ./scripts/run_demo.sh bringup" > "$OUT/sim.log" 2>&1 & pids+=($!)
setsid bash -c "source '$T/scripts/env.sh'; export ROS_DOMAIN_ID=$ROB; exec ros2 launch lbr_bringup mock.launch.py model:=iiwa7 ctrl:=lbr_joint_position_command_controller" > "$OUT/mock.log" 2>&1 & pids+=($!)
sleep 10
setsid bash -c "source '$T/scripts/env.sh'; exec ros2 run medrob_lab_demos sim_to_real_mirror --sim-domain $SIM --robot-domain $ROB --ros-args --params-file '$T/ros2_ws/src/medrob_lab_demos/config/mirror_safe.yaml' -p log_path:='$OUT/mirror_log.csv'" > "$OUT/mirror.log" 2>&1 & pids+=($!)
source "$T/scripts/env.sh"
sleep 5
echo "== align"; ROS_DOMAIN_ID=$ROB timeout 20 ros2 service call /mirror/align std_srvs/srv/Trigger | tail -1
sleep 15
echo "== arm"; ROS_DOMAIN_ID=$ROB timeout 20 ros2 service call /mirror/arm std_srvs/srv/SetBool "{data: true}" | tail -1
sleep 2
for p in line_x_30mm line_y_30mm line_z_30mm square_xy_40mm joint_wave; do
  echo "== check $p"; ros2 run medrob_lab_demos twin_program "$T/programs/$p.json" --sim-domain $SIM --check-only 2>&1 | grep -v "b3Warning\|inertial\|argv\|pybullet build\|^iiwa7_link_ee$\|^$"
done
for p in line_x_30mm square_xy_40mm joint_wave; do
  echo "== run $p ($(date +%T.%N | cut -c1-12))"; echo "$p $(date +%s.%N)" >> "$OUT/runs.txt"
  ros2 run medrob_lab_demos twin_program "$T/programs/$p.json" --sim-domain $SIM 2>&1 | grep -v "b3Warning\|inertial\|argv\|pybullet build\|^iiwa7_link_ee$\|^$"
  sleep 3; echo "end $(date +%s.%N)" >> "$OUT/runs.txt"
done
echo "== disarm"; ROS_DOMAIN_ID=$ROB timeout 20 ros2 service call /mirror/arm std_srvs/srv/SetBool "{data: false}" | tail -1
sleep 2
echo "results in $OUT"
