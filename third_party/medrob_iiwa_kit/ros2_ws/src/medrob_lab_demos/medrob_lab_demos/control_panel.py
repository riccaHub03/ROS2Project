"""Tabs of the mirror window: joint jogs, Cartesian jogs, programs and node information.

Every motion is a goal for the PyBullet twin (never for the robot directly); the robot follows the twin through
sim_to_real_mirror. Motion needs the mirror armed, not on hold and the twin idle, and every goal is planned first with
the twin's own kinematics and refused if a joint would leave the mirror's box around the armed pose (twin_control).
"""
from __future__ import annotations

import math
import time
from pathlib import Path

import numpy as np
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QComboBox, QFileDialog, QFrame, QGridLayout, QHBoxLayout, QLabel, QPushButton, QSpinBox,
                             QTabWidget, QVBoxLayout, QWidget)

from .twin_control import PROGRAM_DIR, ProgramRunner, check_program, joint_targets, load_program, program_steps, quat_to_rpy

FRI_STATES = {0: "IDLE", 1: "MONITORING_WAIT", 2: "MONITORING_READY", 3: "COMMANDING_WAIT", 4: "COMMANDING_ACTIVE"}
MODES = {0: "T1", 1: "T2", 2: "AUT"}
LIMITS_DEG = (170, 120, 170, 120, 170, 120, 175)
CAUGHT_UP_RAD = math.radians(0.5)

TAB_STYLE = """
QTabWidget::pane { border: 1px solid #1f3049; border-radius: 10px; background: #101b2c; top: -1px; }
QTabBar::tab { background: #0f1a2b; color: #8ea2bd; padding: 8px 14px; font-size: 15px; min-width: 72px; border: 1px solid #1f3049;
               border-bottom: none; border-top-left-radius: 8px; border-top-right-radius: 8px; margin-right: 3px; }
QTabBar::tab:selected { background: #101b2c; color: #f2f6fb; font-weight: bold; }
QComboBox, QSpinBox { background: #172a43; color: #dce7f5; border: 1px solid #2a4366; border-radius: 6px;
                      padding: 5px 8px; font-size: 15px; min-height: 22px; }
QComboBox QAbstractItemView { background: #172a43; color: #dce7f5; selection-background-color: #2c6bd1; }
QLabel#mono { font-family: "DejaVu Sans Mono"; font-size: 13px; color: #dce7f5; }
QLabel#jointName { font-size: 15px; font-weight: bold; color: #dce7f5; }
QLabel#jointValue { font-family: "DejaVu Sans Mono"; font-size: 14px; color: #c9d6e8; }
QLabel#progName { font-size: 16px; font-weight: bold; color: #f2f6fb; }
QPushButton#jog { min-width: 44px; max-width: 56px; padding: 6px 4px; font-size: 18px; font-weight: bold; }
QPushButton#cart { min-width: 76px; padding: 8px 6px; font-size: 16px; font-weight: bold; }
"""


def _deg(x):
    return round(math.degrees(x), 1) + 0.0      # + 0.0 turns -0.0 into 0.0 for display


class ControlPanel(QFrame):
    def __init__(self, window, link, planner, planner_error: str | None = None):
        super().__init__(objectName="panel")
        self.window, self.link, self.planner, self.planner_error = window, link, planner, planner_error
        self.setFixedWidth(452)
        self.setStyleSheet(TAB_STYLE)
        self.twin_busy, self.last_event, self.runner = False, None, None
        self.busy_at = -1e9
        self.program, self.check_ok = None, False
        self._graph, self._graph_at, self._info_at = ("", ""), -1e9, -1e9
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 14, 14, 14)
        self.tabs = QTabWidget()
        self.tabs.setElideMode(Qt.ElideNone)
        self.tabs.setUsesScrollButtons(False)
        self.tabs.addTab(self._joint_tab(), "Joint")
        self.tabs.addTab(self._cart_tab(), "Cartesian")
        self.tabs.addTab(self._program_tab(), "Program")
        self.tabs.addTab(self._info_tab(), "Info")
        lay.addWidget(self.tabs, 1)
        self.status = QLabel(objectName="caption")
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(40)
        lay.addWidget(self.status)

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _button(text, slot, name=None):
        b = QPushButton(text)
        if name:
            b.setObjectName(name)
        b.setFocusPolicy(Qt.NoFocus)
        b.clicked.connect(slot)
        return b

    @staticmethod
    def _caption(text):
        c = QLabel(text, objectName="caption")
        c.setWordWrap(True)
        return c

    def _can_move(self, snap) -> tuple[bool, str]:
        w = self.window
        status = snap["status"] or {}
        if not w.armed or w.q0 is None:
            return False, "Arm the mirror first: every goal is checked against the armed pose."
        if status.get("hold"):
            return False, "On hold: resume (H) first."
        if snap["q_sim"] is None:
            return False, "No twin joint states."
        if self.twin_busy and time.monotonic() - self.busy_at > 150.0:
            self.twin_busy = False          # no result from the twin for 150 s: do not lock the buttons forever
        if self.twin_busy:
            return False, "The twin is still moving."
        if self.runner is not None and not self.runner.done:
            return False, "A program is running."
        return True, ""

    def say(self, text, level="info"):
        self.window.say(text, level)

    # ------------------------------------------------------------------ joint tab
    def _joint_tab(self):
        tab = QWidget()
        v = QVBoxLayout(tab)
        v.setSpacing(8)
        row = QHBoxLayout()
        row.addWidget(QLabel("Step", objectName="stepTitle"))
        self.joint_step = QComboBox()
        self.joint_step.addItems(["1°", "2°", "5°", "10°"])
        self.joint_step.setCurrentIndex(2)
        row.addWidget(self.joint_step)
        row.addStretch()
        v.addLayout(row)
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)
        self.joint_values, self.jog_buttons = [], []
        for j in range(7):
            grid.addWidget(QLabel(f"A{j + 1}", objectName="jointName"), j, 0)
            minus = self._button("−", lambda _=False, j=j: self.jog_joint(j, -1), "jog")
            plus = self._button("+", lambda _=False, j=j: self.jog_joint(j, +1), "jog")
            value = QLabel("—", objectName="jointValue")
            grid.addWidget(minus, j, 1)
            grid.addWidget(value, j, 2)
            grid.addWidget(plus, j, 3)
            self.joint_values.append(value)
            self.jog_buttons += [minus, plus]
        grid.setColumnStretch(2, 1)
        v.addLayout(grid)
        self.back_button = self._button("Back to the armed pose", self.back_to_armed)
        v.addWidget(self.back_button)
        v.addWidget(self._caption("Each press is one joint goal for the twin (about 4 s); the robot follows. "
                                  "Values: twin angle, and in brackets the change since arming."))
        v.addStretch()
        return tab

    def jog_joint(self, j, sign):
        snap = self.link.snapshot()
        ok, why = self._can_move(snap)
        if not ok:
            self.say(why, "warn")
            return
        step = math.radians(float(self.joint_step.currentText().rstrip("°")))
        target = snap["q_sim"].copy()
        target[j] += sign * step
        self._send_joint(target, f"A{j + 1} {'+' if sign > 0 else '−'}{self.joint_step.currentText()}")

    def back_to_armed(self):
        snap = self.link.snapshot()
        ok, why = self._can_move(snap)
        if not ok:
            self.say(why, "warn")
            return
        self._send_joint(self.window.q0.copy(), "back to the armed pose")

    def _send_joint(self, target, what):
        if self.planner is not None:
            ok, msg, _ = self.planner.check_joints(self.window.q0, [target], what)
        else:
            dev = np.max(np.abs(target - self.window.q0))
            ok, msg = dev < self.window.box - math.radians(3), f"{what}: beyond the mirror's box"
        if not ok:
            self.say(msg, "warn")
            return
        self.link.send_goal(target)
        self.twin_busy, self.busy_at = True, time.monotonic()
        self.say(f"Twin goal: {what}.", "info")

    # ------------------------------------------------------------------ Cartesian tab
    def _cart_tab(self):
        tab = QWidget()
        v = QVBoxLayout(tab)
        v.setSpacing(8)
        row = QHBoxLayout()
        row.addWidget(QLabel("Step", objectName="stepTitle"))
        self.cart_step = QComboBox()
        self.cart_step.addItems(["5 mm", "10 mm", "20 mm", "50 mm"])
        self.cart_step.setCurrentIndex(1)
        row.addWidget(self.cart_step)
        row.addStretch()
        v.addLayout(row)
        self.tcp_label = QLabel("—", objectName="mono")
        self.tcp_label.setTextFormat(Qt.RichText)
        v.addWidget(self.tcp_label)
        grid = QGridLayout()
        grid.setSpacing(8)
        self.cart_buttons = []
        for r, axis in enumerate("XYZ"):
            for c, sign in enumerate((-1, +1)):
                b = self._button(f"{'−' if sign < 0 else '+'}{axis}", lambda _=False, a=r, s=sign: self.jog_cart(a, s), "cart")
                grid.addWidget(b, r, c)
                self.cart_buttons.append(b)
        v.addLayout(grid)
        v.addWidget(self._caption("A straight line of the TCP in the robot base frame lbr_link_0, 0.04 m/s, "
                                  "orientation kept. Planned first with the twin's IK; refused if a joint would "
                                  "leave the mirror's box."))
        if self.planner is None:
            v.addWidget(self._caption(f"Cartesian control is off: {self.planner_error}"))
        v.addStretch()
        return tab

    def jog_cart(self, axis, sign):
        snap = self.link.snapshot()
        ok, why = self._can_move(snap)
        if not ok or self.planner is None:
            self.say(why or f"Cartesian control is off: {self.planner_error}", "warn")
            return
        step = float(self.cart_step.currentText().split()[0]) / 1000.0
        xyz, quat = self.planner.fk(snap["q_sim"])
        target = list(np.asarray(xyz) + np.eye(3)[axis] * sign * step)
        what = f"TCP {'+' if sign > 0 else '−'}{'XYZ'[axis]} {self.cart_step.currentText()}"
        ok, msg, info = self.planner.check_cartesian(snap["q_sim"], self.window.q0, [(target, quat)], what)
        if not ok:
            self.say(msg, "warn")
            return
        self.link.send_pose(target, quat)
        self.twin_busy, self.busy_at = True, time.monotonic()
        self.say(f"Twin goal: {what} (about {info['duration_s']:.1f} s).", "info")

    # ------------------------------------------------------------------ program tab
    def _program_tab(self):
        tab = QWidget()
        v = QVBoxLayout(tab)
        v.setSpacing(8)
        v.addWidget(self._button("Load program …", self.load_dialog))
        self.prog_name = QLabel("No program loaded", objectName="progName")
        self.prog_name.setWordWrap(True)
        v.addWidget(self.prog_name)
        self.prog_desc = self._caption(f"Programs are JSON files in {PROGRAM_DIR}.")
        v.addWidget(self.prog_desc)
        self.amp_row = QWidget()
        h = QHBoxLayout(self.amp_row)
        h.setContentsMargins(0, 0, 0, 0)
        h.addWidget(QLabel("Amplitude (mm)", objectName="stepTitle"))
        self.amp = QSpinBox()
        self.amp.setRange(1, 150)
        h.addWidget(self.amp)
        h.addWidget(QLabel("Cycles", objectName="stepTitle"))
        self.cycles = QSpinBox()
        self.cycles.setRange(1, 40)
        h.addWidget(self.cycles)
        h.addStretch()
        self.amp.valueChanged.connect(lambda _: self._invalidate())
        self.cycles.valueChanged.connect(lambda _: self._invalidate())
        self.amp_row.setVisible(False)
        v.addWidget(self.amp_row)
        row = QHBoxLayout()
        self.check_button = self._button("Check", self.check)
        self.run_button = self._button("Run", self.run)
        self.stop_button = self._button("Stop", self.stop)
        self.run_button.setProperty("role", "primary")
        self.stop_button.setProperty("role", "danger")
        for b in (self.check_button, self.run_button, self.stop_button):
            row.addWidget(b)
        v.addLayout(row)
        self.check_label = self._caption("")
        v.addWidget(self.check_label)
        self.progress = QLabel("", objectName="stepTitle")
        self.progress.setWordWrap(True)
        v.addWidget(self.progress)
        v.addWidget(self._caption("Run sends one twin goal per step and waits at every corner until the robot has "
                                  "caught up (gap below 0.5°), so the robot reaches every corner. Stop cancels the "
                                  "twin's motion; the robot stops with it."))
        v.addStretch()
        return tab

    def load_dialog(self):
        path, _ = QFileDialog.getOpenFileName(self, "Load program", str(PROGRAM_DIR), "Programs (*.json)")
        if path:
            self.load(path)

    def load(self, path):
        try:
            self.program = load_program(path)
        except (OSError, ValueError) as exc:
            self.say(f"Cannot load {Path(path).name}: {exc}", "error")
            return
        p = self.program
        self.prog_name.setText(p["name"])
        self.prog_desc.setText(f"{p['description']}\n({Path(path).name}, type {p['type']})")
        line = p["type"] == "cartesian_line"
        self.amp_row.setVisible(line)
        if line:
            self.amp.blockSignals(True)
            self.cycles.blockSignals(True)
            self.amp.setValue(int(round(p["amplitude_mm"])))
            self.cycles.setValue(int(p.get("cycles", 1)))
            self.amp.blockSignals(False)
            self.cycles.blockSignals(False)
        self._invalidate()
        self.say(f"Loaded {p['name']}. Check it, then Run.", "info")

    def _invalidate(self):
        self.check_ok = False
        self.check_label.setText("")

    def _current_program(self):
        p = dict(self.program)
        if p["type"] == "cartesian_line":
            p["amplitude_override_mm"] = float(self.amp.value())
            p["cycles"] = int(self.cycles.value())
        return p

    def check(self):
        snap = self.link.snapshot()
        if self.program is None or snap["q_sim"] is None:
            self.say("Load a program first (and start the twin).", "warn")
            return False
        if self.planner is None and self.program["type"] != "joint_sequence":
            self.say(f"Cartesian programs are off: {self.planner_error}", "warn")
            return False
        q0 = self.window.q0 if self.window.armed and self.window.q0 is not None else snap["q_sim"]
        if self.planner is not None:
            ok, msg, info = check_program(self._current_program(), snap["q_sim"], q0, self.planner)
        else:
            targets = joint_targets(self.program, snap["q_sim"])
            dev = np.max(np.abs(np.asarray(targets) - q0), axis=0)
            ok, msg = bool(dev.max() < self.window.box - math.radians(3)), "beyond the mirror's box"
            info = dict(duration_s=4.0 * len(targets), max_dev_deg=np.degrees(dev).round(1).tolist())
        self.check_ok = ok
        if info is None:
            self.check_label.setText(msg)
        else:
            j = int(np.argmax(info["max_dev_deg"]))
            self.check_label.setText(
                f"{'OK' if ok else 'REFUSED'}: about {info['duration_s']:.0f} s of motion plus the corner stops; "
                f"largest joint change A{j + 1} {info['max_dev_deg'][j]:.1f}° (box {_deg(self.window.box):.0f}°)."
                + ("" if ok else f"\n{msg}"))
        if not (self.window.armed and self.window.q0 is not None):
            self.check_label.setText(self.check_label.text() + "\nChecked from the current pose; arm before Run.")
        return ok

    def run(self):
        snap = self.link.snapshot()
        ok, why = self._can_move(snap)
        if not ok:
            self.say(why, "warn")
            return
        if not self.check():           # always re-checked from the current pose
            self.say("The program does not fit in the mirror's box from here (see the Program tab).", "warn")
            return
        prog = self._current_program()
        steps = program_steps(prog, snap["q_sim"], self.planner) if self.planner is not None else \
            [(f"joint goal {i + 1}", "joint", q) for i, q in enumerate(joint_targets(prog, snap["q_sim"]))]
        self.runner = ProgramRunner(steps, self.link.send_pose, self.link.send_goal, dwell_s=1.0)
        self.say(f"Running {prog['name']}: {len(steps)} steps.", "ok")

    def stop(self):
        if self.runner is not None and not self.runner.done:
            self.runner.stop()
        self.link.cancel_twin()
        self.say("Stop: the twin's motion is cancelled; the robot stops with it.", "warn")

    # ------------------------------------------------------------------ info tab
    def _info_tab(self):
        tab = QWidget()
        v = QVBoxLayout(tab)
        self.info = QLabel("—", objectName="mono")
        self.info.setTextFormat(Qt.RichText)
        self.info.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        self.info.setWordWrap(True)
        v.addWidget(self.info, 1)
        return tab

    # ------------------------------------------------------------------ events and updates
    def on_twin_event(self, ev: dict):
        kind = ev.get("event")
        if kind == "accepted":
            self.twin_busy, self.busy_at = True, time.monotonic()
        elif kind in ("succeeded", "failed", "rejected"):
            self.twin_busy = False
        if kind in ("accepted", "succeeded", "failed", "rejected"):
            self.last_event = (time.strftime("%H:%M:%S"), kind, ev.get("reason") or ev.get("kind") or "")
        if self.runner is not None:
            self.runner.on_event(ev, time.monotonic())

    def tick(self, snap):
        if self.runner is None or self.runner.done:
            return
        w = self.window
        status = snap["status"] or {}
        if not w.armed or status.get("hold"):
            self.runner.stop("the mirror was disarmed or put on hold")
            self.link.cancel_twin()
        else:
            gap = status.get("twin_gap_rad")
            self.runner.tick(time.monotonic(), None if gap is None else gap < CAUGHT_UP_RAD)
        self.progress.setText(self.runner.text())
        if self.runner.done:
            level = "ok" if self.runner.phase == "done" else "warn"
            self.say(f"Program {self.runner.text()}.", level)

    def refresh(self, snap):
        can, why = self._can_move(snap)
        for b in self.jog_buttons + self.cart_buttons + [self.back_button]:
            b.setEnabled(can and (b not in self.cart_buttons or self.planner is not None))
        running = self.runner is not None and not self.runner.done
        self.run_button.setEnabled(can and self.program is not None)
        self.stop_button.setEnabled(running or self.twin_busy)
        self.check_button.setEnabled(self.program is not None and snap["q_sim"] is not None)
        self.status.setText("" if can else why)
        q_sim, q_rob, q0 = snap["q_sim"], snap["q_robot"], self.window.q0
        for j, lab in enumerate(self.joint_values):
            if q_sim is None:
                lab.setText("—")
                continue
            since = f"  ({_deg(q_sim[j] - q0[j]):+5.1f})" if (self.window.armed and q0 is not None) else ""
            lab.setText(f"{_deg(q_sim[j]):7.1f}°{since}")
        if self.planner is not None and q_sim is not None:
            xyz, quat = self.planner.fk(q_sim)
            rpy = np.degrees(quat_to_rpy(quat))
            txt = (f"twin TCP  x {xyz[0] * 1000:7.1f}  y {xyz[1] * 1000:7.1f}  z {xyz[2] * 1000:7.1f} mm<br>"
                   f"          r {rpy[0]:6.1f}  p {rpy[1]:6.1f}  y {rpy[2]:6.1f} deg")
            if q_rob is not None:
                xr, _ = self.planner.fk(q_rob)
                txt += (f"<br>robot TCP x {xr[0] * 1000:7.1f}  y {xr[1] * 1000:7.1f}  z {xr[2] * 1000:7.1f} mm"
                        f"<br>twin − robot {np.linalg.norm(np.subtract(xyz, xr)) * 1000:6.1f} mm")
            self.tcp_label.setText(txt.replace(" ", "&nbsp;").replace("<br>&nbsp;", "<br>"))
        now = time.monotonic()
        if self.tabs.currentIndex() == 3 and now - self._info_at > 0.3:
            self._info_at = now
            self._refresh_info(snap)

    def _refresh_info(self, snap):
        now = time.monotonic()
        if now - self._graph_at > 2.0:
            self._graph_at = now
            self._graph = self.link.graph()
        q_sim, q_rob, q0, status = snap["q_sim"], snap["q_robot"], self.window.q0, snap["status"] or {}
        rows = ["<b>joint   twin°   robot°   Δ°   armed+°  to limit°</b>"]
        for j in range(7):
            ts = "   —  " if q_sim is None else f"{_deg(q_sim[j]):6.1f}"
            rs = "   —  " if q_rob is None else f"{_deg(q_rob[j]):6.1f}"
            d = "  — " if q_sim is None or q_rob is None else f"{_deg(q_sim[j] - q_rob[j]):4.1f}"
            s = "   — " if q0 is None or q_sim is None or not self.window.armed else f"{_deg(q_sim[j] - q0[j]):+5.1f}"
            q = q_rob if q_rob is not None else q_sim
            lim = "  —" if q is None else f"{LIMITS_DEG[j] - abs(_deg(q[j])):5.1f}"
            rows.append(f"A{j + 1}    {ts}   {rs}   {d}   {s}    {lim}")
        fri, mode = snap.get("fri"), snap.get("mode")
        rows += ["", f"<b>FRI</b> {FRI_STATES.get(fri, '—') if fri is not None else 'no /lbr/state'}   "
                     f"<b>mode</b> {MODES.get(mode, '—') if mode is not None else '—'}",
                 f"<b>rates</b> twin {snap.get('rate_sim', 0):5.1f} Hz   robot {snap.get('rate_robot', 0):5.1f} Hz",
                 f"<b>mirror</b> {'armed' if status.get('armed') else 'not armed'}"
                 f"{' · hold' if status.get('hold') else ''}{' · aligning' if status.get('aligning') else ''}",
                 f"   clamped {status.get('clamped', '—')}  vel-lim {status.get('vel_limited', '—')}  "
                 f"tcp-lim {status.get('tcp_limited', '—')}",
                 f"   last reason: {status.get('last_reason', '—')}",
                 f"<b>twin</b> {'moving' if self.twin_busy else 'idle'}"
                 + (f" · last {self.last_event[1]} at {self.last_event[0]} {self.last_event[2]}" if self.last_event else "")]
        if self.runner is not None:
            rows.append(f"<b>program</b> {self.runner.text()}")
        rows += ["", f"<b>nodes, twin domain {self.window.sim_domain}</b>", self._graph[0] or "—",
                 f"<b>nodes, robot domain {self.window.robot_domain}</b>", self._graph[1] or "—"]
        self.info.setText("<br>".join(r.replace("  ", "&nbsp;&nbsp;") for r in rows))
