#!/usr/bin/env bash
# Every offline test of the kit, one after the other (no robot, no camera; about 10 minutes), then a summary.
#   bash scripts/test_all_mock.sh
# Each test runs in its own ROS domains (75-88), so a real driver in domain 30 is not disturbed.
K="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$K/scripts/env.sh"
OUT="$K/results/test_all_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
names=(); codes=()
run() {   # run <name> <command...>
  local name=$1; shift
  printf '== %-22s ' "$name"
  ( "$@" ) > "$OUT/$name.log" 2>&1
  local c=$?; names+=("$name"); codes+=("$c")
  echo "exit $c"
}
run twin_program bash "$K/scripts/test_twin_program_mock.sh"
run control_panel bash "$K/scripts/test_control_panel_mock.sh"
run move_demo bash "$K/examples/test_move_demo_mock.sh"
D=75                                   # twist-controller mock for the Cartesian window
setsid bash "$K/scripts/twist_mock.sh" $D > "$OUT/twist_mock.log" 2>&1 & TM=$!
sleep 12
run cartesian_supervisor python3 "$K/scripts/test_cartesian_jog_mock.py" $D
run cartesian_handover python3 "$K/scripts/test_cartesian_handover_mock.py" $D
run cartesian_window env QT_QPA_PLATFORM=offscreen timeout 90 python3 "$K/scripts/cartesian_jog_gui_smoke.py" $D "$OUT/cartesian_window"
kill -INT -- -$TM 2>/dev/null; sleep 3; kill -KILL -- -$TM 2>/dev/null
echo
echo "== key lines (logs in $OUT)"
grep -hE "^== run|refused|line done|moving back out|jog towards the base|plain switch|hand-over|\[after back\]|\[holding \+Z\]|done|STOPPED|Traceback" \
  "$OUT"/twin_program.log "$OUT"/move_demo.log "$OUT"/cartesian_*.log 2>/dev/null | cut -c1-160
grep -hE "PASS|FAIL|ok |summary" "$OUT"/control_panel.log 2>/dev/null | tail -8 | cut -c1-160
failed=0; for i in "${!names[@]}"; do [ "${codes[$i]}" = 0 ] || failed=1; done
[ $failed = 0 ] && echo "all tests exited with 0" || echo "some tests failed: see the logs above"
exit $failed
