#!/usr/bin/env python3
"""Smoke test of the cartesian_jog window on the lbr-stack mock (domain 79): Switch -> hold +Z 2 s -> Back."""
import sys
from PyQt5.QtWidgets import QApplication, QLabel, QMainWindow, QPushButton
from PyQt5.QtCore import QTimer
import medrob_lab_demos.cartesian_jog as cj

orig_show = QMainWindow.show


def show(self):
    orig_show(self)
    win = self

    def btn(t):
        return [b for b in win.findChildren(QPushButton) if b.text().startswith(t)][0]

    def dump(tag):
        texts = [l.text() for l in win.findChildren(QLabel)]
        print(f"[{tag}] status: {texts[1]!r} | message: {texts[-1]!r}", flush=True)

    steps = [(2500, lambda: dump("start")),
             (2600, lambda: btn("Switch to Cartesian").click()), (3500, lambda: dump("after switch")),
             (4000, lambda: btn("+Z").pressed.emit()), (5000, lambda: dump("holding +Z")),
             (6000, lambda: btn("+Z").released.emit()), (6500, lambda: dump("released")),
             (7000, lambda: btn("Back to joint").click()), (7100, lambda: dump("switching back")),
             (9500, lambda: dump("after back")), (9600, lambda: self.close())]   # close() goes through closeEvent like the window button
    for ms, f in steps:
        QTimer.singleShot(ms, f)


QMainWindow.show = show
sys.argv = ["cartesian_jog", "--domain", sys.argv[1] if len(sys.argv) > 1 else "79", "--log-dir", sys.argv[2]]
cj.main()
