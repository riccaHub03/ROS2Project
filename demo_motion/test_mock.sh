#!/usr/bin/env bash
# Rehearse move_demo.py on lbr-stack mock hardware (no robot): driver mock + demo, then stop the mock by PID.
# Usage: demo_motion/test_mock.sh [extra move_demo.py args]
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/../env.sh"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TEST:-78}
out="$here/results/tests"
mkdir -p "$out"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT -- -"$p" 2>/dev/null; done; sleep 2; for p in "${pids[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done; }
trap cleanup EXIT
setsid ros2 launch lbr_bringup mock.launch.py model:=iiwa7 ctrl:=lbr_joint_position_command_controller > "$out/mock.log" 2>&1 & pids+=($!)
sleep 8
python3 "$here/move_demo.py" --yes --log-dir "$out" "$@"
