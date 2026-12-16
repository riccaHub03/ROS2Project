#!/usr/bin/env bash
# Operating-mode interlock on lbr-stack mock hardware + a fake /lbr/state (own ROS domain 76):
#   1 AUT without --aut -> refused          2 AUT with --aut and y -> runs to the end
#   2b AUT, answer n -> not started (--yes is ignored in AUT)   3 AUT -> T1 during the run -> stopped
C="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$C/env.sh"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TEST:-76}
OUT="$C/results/tests/aut_interlock_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT -- -"$p" 2>/dev/null; done; sleep 2; for p in "${pids[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done; }
trap cleanup EXIT
cd "$C"
setsid ros2 launch lbr_bringup mock.launch.py model:=iiwa7 ctrl:=lbr_joint_position_command_controller > "$OUT/mock.log" 2>&1 & pids+=($!)
sleep 8
setsid python3 tests/fake_lbr_state.py --mode AUT > "$OUT/state1.log" 2>&1 & sp=$!; pids+=($sp)
sleep 2
echo "== 1 AUT without --aut"
python3 demo_motion/move_demo.py --scale 0.3 --log-dir "$OUT" < /dev/null 2>&1 | tail -2; echo "exit ${PIPESTATUS[0]}"
echo "== 2 AUT with --aut, typed y"
echo y | python3 demo_motion/move_demo.py --aut --scale 0.3 --log-dir "$OUT" 2>&1 | grep -v "^  ->" | tail -9; echo "exit ${PIPESTATUS[1]}"
echo "== 2b AUT with --aut, answer n"
echo n | python3 demo_motion/move_demo.py --aut --yes --scale 0.3 --log-dir "$OUT" 2>&1 | tail -3; echo "exit ${PIPESTATUS[1]}"
kill -INT -- -"$sp" 2>/dev/null; sleep 1
setsid python3 tests/fake_lbr_state.py --mode AUT --switch-after 9 --to T1 > "$OUT/state3.log" 2>&1 & pids+=($!)
sleep 2
echo "== 3 AUT -> T1 during the run (switch 9 s after the fake state started)"
echo y | python3 demo_motion/move_demo.py --aut --scale 0.6 --log-dir "$OUT" 2>&1 | grep -v "^  ->" | tail -4; echo "exit ${PIPESTATUS[1]}"
echo "done: $OUT"
