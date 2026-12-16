#!/usr/bin/env bash
# Mock rehearsal of the whole hand-eye procedure in ROS: lbr-stack mock hardware + fake D456 (known truth) ->
# handeye_collect -> handeye_solve -> compare with the truth -> handeye_verify --move. Own ROS domain (77).
#   bash tests/mock_e2e.sh            -> results/tests/mock_e2e_<time>/
#   MODE=AUT bash tests/mock_e2e.sh   -> same with a fake /lbr/state in AUT: collect and verify run with --aut and a typed y
#   MOCK_BOARD=config/board_chessboard_test_9x6_30mm.json bash tests/mock_e2e.sh   -> with a plain chessboard
#   MOCK_BOARD=config/board_chessboard_5x7_21mm.json MOCK_MOUNT=arm MODE=AUT bash tests/mock_e2e.sh   -> the lab plate,
#       mounted like the real one (flat on the flange face, printed side towards the arm, ~10 cm off the axis)

C="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$C/env.sh"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TEST:-77}
OUT="$C/results/tests/mock_e2e_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
export CALIB_RESULTS="$OUT"          # the scripts write their folders inside the test folder
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT -- -"$p" 2>/dev/null; done; sleep 2; for p in "${pids[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done; }
trap cleanup EXIT
cd "$C"
python3 tests/mock_prepare.py truth "$OUT" 2>&1 | grep -v UserWarning
setsid ros2 launch lbr_bringup mock.launch.py model:=iiwa7 ctrl:=lbr_joint_position_command_controller > "$OUT/mock.log" 2>&1 & pids+=($!)
sleep 8
python3 tests/mock_prepare.py goto "$OUT" 2>&1 | grep -v UserWarning || { echo "goto failed"; exit 1; }
setsid python3 tests/fake_camera.py "$OUT/truth.json" > "$OUT/fake_camera.log" 2>&1 & pids+=($!)
AUTARG=""
if [ "${MODE:-T1}" = "AUT" ]; then
  setsid python3 tests/fake_lbr_state.py --mode AUT > "$OUT/fake_state.log" 2>&1 & pids+=($!)
  AUTARG="--aut"
  sleep 2
  echo "== collect without --aut must be refused"
  REF="$(python3 scripts/handeye_collect.py --yes --no-window --wait 30 < /dev/null 2>&1 | grep -v UserWarning)"
  echo "$REF" | tail -2
  echo "$REF" | grep -q "Add --aut" || { echo "FAIL: collect without --aut was not refused in AUT"; exit 1; }
  if echo "$REF" | grep -q "terminate called"; then echo "FAIL: unclean exit after the refusal"; exit 1; fi
fi
sleep 4
BOARDARG=""; [ -n "${MOCK_BOARD:-}" ] && BOARDARG="--board $MOCK_BOARD"
# --visibility-calib none: config/handeye_current.json (if any) describes the real camera, not the rendered one
echo "== collect"; echo y | python3 scripts/handeye_collect.py --yes $AUTARG $BOARDARG --no-window --wait 30 --visibility-calib none 2>&1 | grep -v UserWarning | tee "$OUT/collect.log"
COL=$(grep -oE "samples in [^:]+" "$OUT/collect.log" | sed 's/samples in //')
[ -n "$COL" ] || { echo "no collection folder"; exit 1; }
echo "== solve"; python3 scripts/handeye_solve.py "$COL" 2>&1 | grep -v UserWarning | tee "$OUT/solve.log"
SOL=$(ls -d "$COL"/solve_* | tail -1)
echo "== compare with truth"; python3 tests/mock_prepare.py compare "$OUT" "$SOL/handeye.json" 2>&1 | grep -v UserWarning
# --no-visibility: the fake camera does not render the arm, and from its place the model sees the forearm in the way
echo "== verify (held-out poses)"; echo y | python3 scripts/handeye_verify.py --move --yes $AUTARG --no-window --no-visibility --calib "$SOL/handeye.json" 2>&1 | grep -v UserWarning | tee "$OUT/verify.log"
echo "== plan again with the line-of-sight check, using this calibration (dry run, nothing moves)"
python3 scripts/handeye_collect.py --dry-run $AUTARG $BOARDARG --no-window --wait 30 --visibility-calib "$SOL/handeye.json" 2>&1 | grep -v UserWarning | tee "$OUT/plan_visibility.log" | grep -E "line-of-sight|does not match|skipped|poses \("
grep -q "line-of-sight check with" "$OUT/plan_visibility.log" || { echo "FAIL: the line-of-sight check did not use the mock calibration"; exit 1; }
echo "collection: $COL" > "$OUT/paths.txt"; echo "solve: $SOL" >> "$OUT/paths.txt"
echo "done: $OUT"
