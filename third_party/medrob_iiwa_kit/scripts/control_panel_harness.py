#!/usr/bin/env python3
"""Drive the mirror window's control tabs without a person (offscreen Qt): align, arm, run a program, jog a joint,
jog the TCP, try a jog beyond the box, save a picture of every tab. Needs the twin (sim domain), the lbr-stack mock
(robot domain) and sim_to_real_mirror running (scripts/test_control_panel_mock.sh starts them)."""
import argparse
import sys
import time
from pathlib import Path

from PyQt5.QtCore import QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import QApplication

from medrob_lab_demos import mirror_view as mv
from medrob_lab_demos.twin_control import TwinPlanner, load_twin_kinematics

ap = argparse.ArgumentParser()
ap.add_argument("--sim-domain", type=int, default=88)
ap.add_argument("--robot-domain", type=int, default=78)
ap.add_argument("--out", type=Path, required=True)
a = ap.parse_args()
app = QApplication([sys.argv[0]])
app.setFont(QFont("DejaVu Sans", 10))
app.setStyle("Fusion")
link = mv.RosLink(a.sim_domain, a.robot_domain)
scene = mv.Scene(mv._robot_urdf(mv.DEFAULT_TWIN_PROJECT))
win = mv.MirrorWindow(link, scene, a.sim_domain, a.robot_domain, 0.35)
win.sim_domain, win.robot_domain = a.sim_domain, a.robot_domain
win.attach_controls(TwinPlanner(*load_twin_kinematics(), 0.35), None)
win.resize(2060, 1180)
win.show()
cp = win.controls
log = []


def say(*x):
    msg = " ".join(str(v) for v in x)
    log.append(msg)
    print(msg, flush=True)


def pump(seconds, until=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.01)
        if until is not None and until():
            return True
    return until() if until else True


def shot(name, tab):
    cp.tabs.setCurrentIndex(tab)
    pump(0.8)
    win.grab().save(str(a.out / f"{name}.png"))


pump(8, lambda: link.snapshot()["status"] is not None and link.snapshot()["q_robot"] is not None)
say("mirror running:", link.snapshot()["status"] is not None)
shot("tab_info_idle", 3)
win.align()
say("align:", win.message.text())
ready = pump(40, lambda: win._state(link.snapshot(), win._gap(link.snapshot())[0])[0] == "READY TO ARM")
snap = link.snapshot()
say("ready:", ready, "| state:", win._state(snap, win._gap(snap)[0])[0], "| gap deg:", win._gap(snap)[0] and round(win._gap(snap)[0] * 57.3, 2),
    "| status:", {k: snap["status"].get(k) for k in ("robot_state_fresh", "sim_state_fresh", "aligning", "last_reason")} if snap["status"] else None)
pump(10, lambda: "Aligned" in win.message.text())
pump(1.5)
ok = False
for attempt in range(3):
    win.toggle_arm()
    ok = pump(6, lambda: win.armed)
    say(f"arm attempt {attempt + 1}:", ok, "|", win.message.text())
    if ok:
        break
    pump(2)
if not ok:
    (a.out / "harness.log").write_text("\n".join(log) + "\n"); win.close(); sys.exit(1)
say("armed:", ok, "q0 deg:", None if win.q0 is None else [round(v, 1) for v in (win.q0 * 57.2958)])
# program: line X, 20 mm, 1 cycle
cp.load(str(mv.TEACHING_DIR / "programs" / "line_x_30mm.json"))
cp.amp.setValue(20)
cp.cycles.setValue(1)
say("check:", cp.check(), "|", cp.check_label.text().replace("\n", " "))
cp.run()
done = pump(90, lambda: cp.runner is not None and cp.runner.done)
say("program:", cp.runner.text() if cp.runner else None)
shot("tab_program", 2)
# joint jog A6 +5 deg and back
cp.joint_step.setCurrentIndex(2)
cp.jog_joint(5, +1)
pump(1.0)
pump(20, lambda: not cp.twin_busy)
pump(2.0)
q = link.snapshot()["q_robot"]
say("after A6 +5: robot A6 change from armed pose (deg):", round((q[5] - win.q0[5]) * 57.2958, 2))
shot("tab_joint", 0)
cp.back_to_armed()
pump(1.0)
pump(20, lambda: not cp.twin_busy)
pump(2.0)
# Cartesian jog +Z 10 mm
xyz0, _ = cp.planner.fk(link.snapshot()["q_robot"])
cp.cart_step.setCurrentIndex(1)
cp.jog_cart(2, +1)
pump(1.0)
pump(20, lambda: not cp.twin_busy)
pump(2.0)
xyz1, _ = cp.planner.fk(link.snapshot()["q_robot"])
say("after +Z 10 mm: robot TCP moved (mm):", [round((b - c) * 1000, 2) for b, c in zip(xyz1, xyz0)])
shot("tab_cartesian", 1)
# beyond the box: 10 jogs of A1 +5 deg; the 4th should be refused (box 20 deg minus 3 deg margin)
cp.back_to_armed()
pump(1.0)
pump(20, lambda: not cp.twin_busy)
refused_at = None
for i in range(6):
    cp.jog_joint(0, +1)
    msg = win.message.text()
    if "would move" in msg:
        refused_at = i + 1
        say("refused at jog", i + 1, ":", msg)
        break
    pump(1.0)
    pump(20, lambda: not cp.twin_busy)
say("box refusal at jog:", refused_at)
cp.back_to_armed()
pump(1.0)
pump(25, lambda: not cp.twin_busy)
pump(2.0)
win.toggle_arm()
pump(3)
shot("tab_info_end", 3)
(a.out / "harness.log").write_text("\n".join(log) + "\n")
win.close()
