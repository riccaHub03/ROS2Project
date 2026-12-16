#!/usr/bin/env python3
"""End-to-end test of the one-click wizard on lbr-stack mock hardware + fake camera + fake AUT state (ROS domain 78),
without windows: runs handeye_oneclick.sh --mock --here in a pseudo-terminal and answers like an operator
(Enter at pauses, y to the AUT motion questions and y/n questions). Fails on any 'step N failed' menu.
  python3 tests/wizard_mock_test.py   -> results/tests/wizard_mock_<time>/ (wizard log, record sheet)"""
from __future__ import annotations

import os
import re
import sys
import time
from pathlib import Path

import pexpect

ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    day = ROOT / "results" / "tests" / time.strftime("wizard_mock_%Y%m%d_%H%M%S")
    env = dict(os.environ, WIZ_NOWIN="1", OMP_NUM_THREADS="2", OPENBLAS_NUM_THREADS="2", MKL_NUM_THREADS="2")
    child = pexpect.spawn("bash", [str(ROOT / "handeye_oneclick.sh"), "--mock", "--here", "--day", str(day)],
                          env=env, encoding="utf-8", timeout=420, dimensions=(50, 200))
    child.logfile_read = sys.stdout
    patterns = [r"按回车", r"type y to start:", r"\[y/n\]", r"没过：r = 重试", r"全部做完", pexpect.EOF, pexpect.TIMEOUT]
    answers: list[str] = []
    t0 = time.monotonic()
    rc = 1
    while True:
        k = child.expect(patterns)
        if k == 0:
            child.sendline("")
            answers.append("Enter")
        elif k == 1:
            child.sendline("y")
            answers.append("y (motion)")
        elif k == 2:
            child.sendline("y")
            answers.append("y")
        elif k == 3:
            child.sendline("q")                       # the wizard then stops its mock processes itself
            child.expect([pexpect.EOF, pexpect.TIMEOUT], timeout=120)
            print("\nTEST FAILED: a step failed")
            break
        elif k == 4:
            rc = 0
            child.expect([pexpect.EOF, pexpect.TIMEOUT], timeout=60)
            break
        elif k == 5:
            print("\nTEST FAILED: the wizard ended early")
            break
        else:
            print("\nTEST FAILED: timeout")
            child.sendintr()
            child.sendline("q")
            child.expect([pexpect.EOF, pexpect.TIMEOUT], timeout=120)
            break
    child.close(force=True)
    print(f"\nanswers: {answers}\nelapsed {time.monotonic() - t0:.0f} s; folder {day}")
    rec = sorted(day.glob("记录表_*.md"))
    if rc == 0 and rec:
        text = rec[-1].read_text()
        print(text)
        if "**合格**" not in text:
            print("TEST FAILED: record sheet does not say 合格")
            rc = 1
        if re.search(r"\| \? ", text):
            print("note: some record fields are '?'")
        res = sorted(day.glob("相机-基座齐次变换_T_base_camera_*.txt"))
        if not res or "T_base_camera" not in res[-1].read_text() or "## 相机-基座齐次变换" not in text:
            print("TEST FAILED: no 4x4 camera-base transform file, or it is missing from the record sheet")
            rc = 1
        else:
            print(f"transform file: {res[-1].name}")
    elif rc == 0:
        print("TEST FAILED: no record sheet")
        rc = 1
    print("TEST PASSED" if rc == 0 else "TEST FAILED")
    return rc


if __name__ == "__main__":
    sys.exit(main())
