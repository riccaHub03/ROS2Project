"""Operating-mode interlock for the scripts that move the robot.

T1 (and T2) are hold-to-run: the robot moves only while the enabling switch and Start are held, so releasing them
stops it. In AUT the robot moves after one press of Start, without the enabling switch. Motion in AUT therefore needs
--aut on the command line, a typed 'y' every time (--yes does not skip it) and a 3 s countdown; the stream also stops
when the operating mode changes during a run (RobotLink).
"""
from __future__ import annotations

import sys
import time

from .rosio import MODE_NAMES

HOLD_TO_RUN = (0, 1)          # T1, T2


def mode_name(robot) -> str:
    """'T1', 'T2', 'AUT' or 'unknown' (mock hardware has no /lbr/state)."""
    if robot.mode is None or not robot.has_fri_state():
        return "unknown"
    return MODE_NAMES.get(robot.mode, f"mode {robot.mode}")


def check_mode(robot, allow_aut: bool, log=print) -> str:
    """Exit unless motion is allowed in the robot's operating mode. Returns the mode name."""
    name = mode_name(robot)
    if name == "unknown":
        log("note: no /lbr/state (mock hardware?): operating mode not checked")
        return name
    log(f"operating mode: {name}")
    if robot.mode not in HOLD_TO_RUN and not allow_aut:
        sys.exit(f"the robot is in {name}: it would move without the enabling switch. Add --aut to allow motion in "
                 f"{name} (asks for y and counts down 3 s every time), or switch the smartPAD to T1.")
    return name


def is_aut(name: str) -> bool:
    return name not in ("T1", "T2", "unknown")


def hold_hint(name: str) -> str:
    if is_aut(name):
        return "stop at any time: q in the window or Ctrl-C here, or the STOP key / emergency stop on the smartPAD"
    return "keep holding the enabling switch and Start the whole time"


def restart_hint(name: str) -> str:
    if is_aut(name):
        return "restart the driver, start LBRServer again (press Start once)"
    return "restart the driver, start LBRServer again, hold the enabling switch + Start"


def confirm(name: str, yes: bool, prompt: str) -> bool:
    """T1: 'y' unless --yes. AUT: banner, typed 'y' (always) and a 3 s countdown that Ctrl-C cancels."""
    if not is_aut(name):
        return yes or input(f"{prompt} [y/N] ").strip().lower() == "y"
    print(f"\n*** {name}: the robot will move WITHOUT the enabling switch ***\n"
          "    - nobody within reach of the arm, the emergency stop within your reach\n"
          f"    - {hold_hint(name)}")
    if yes:
        print("    (--yes does not skip this question in AUT)")
    if input(f"{prompt} type y to start: ").strip().lower() != "y":
        return False
    try:
        for k in (3, 2, 1):
            print(f"    starting in {k} s (Ctrl-C cancels)", flush=True)
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("    cancelled")
        return False
    return True
