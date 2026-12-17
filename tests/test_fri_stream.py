"""Executor of the validated joint path on the real iiwa: planning, limits and stop conditions (pure logic, no robot)."""

import tempfile
import unittest
from pathlib import Path

import numpy as np

from pipeline.common.report import StageError
from pipeline.real import fri_stream as fs

HOME = np.array([0.0, 0.35, 0.0, -1.3, 0.0, 1.0, 0.0])


def sweep(delta, n=481, joint=0):
    """A smooth 2 s move (240 Hz) of one joint by ``delta`` rad starting at HOME."""
    s = 0.5 * (1 - np.cos(np.pi * np.linspace(0, 1, n)))
    q = np.tile(HOME, (n, 1))
    q[:, joint] += s * delta
    return q


class PathTests(unittest.TestCase):
    def test_phases_are_loaded_in_numeric_order_and_validated(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "p.npz"
            np.savez(path, phase_10=sweep(0.1), phase_2=sweep(0.2), phase_0=sweep(0.3))
            phases = fs.load_phases(str(path))
            self.assertEqual([round(p[-1, 0], 2) for p in phases], [0.3, 0.2, 0.1])
            bad = Path(tmp) / "bad.npz"
            np.savez(bad, phase_0=np.zeros((5, 6)))
            with self.assertRaises(StageError):
                fs.load_phases(str(bad))
            np.savez(Path(tmp) / "none.npz", other=np.zeros(3))
            with self.assertRaises(StageError):
                fs.load_phases(str(Path(tmp) / "none.npz"))

    def test_resample_slows_a_fast_path_and_keeps_its_shape(self):
        fast = sweep(1.0, n=241)                                  # 1 rad in 1 s: peak ~1.57 rad/s, far above 0.2
        slow = fs.resample(fast, vmax=0.2)
        self.assertLessEqual(fs.max_speed(slow, 1 / fs.RATE_HZ), 0.2 + 1e-3)
        np.testing.assert_allclose(slow[0], fast[0], atol=1e-9)
        np.testing.assert_allclose(slow[-1], fast[-1], atol=1e-9)
        mid = slow[len(slow) // 2, 0] - HOME[0]
        self.assertAlmostEqual(mid, 0.5, delta=0.02)              # same geometry, only slower
        self.assertGreater(len(slow), len(fast) * 100 / 240)     # longer in time

    def test_an_already_slow_path_is_not_stretched(self):
        gentle = sweep(0.05, n=481)
        self.assertAlmostEqual((len(fs.resample(gentle, vmax=0.2)) - 1) / fs.RATE_HZ, (len(gentle) - 1) / 240, delta=0.02)

    def test_approach_is_smooth_and_respects_the_speed(self):
        move = fs.approach(HOME, HOME + np.array([0.2, 0, 0, 0, 0, 0, 0]), 0.2)
        np.testing.assert_allclose(move[0], HOME)
        np.testing.assert_allclose(move[-1], HOME + [0.2, 0, 0, 0, 0, 0, 0], atol=1e-12)
        self.assertLessEqual(fs.max_speed(move, 1 / fs.RATE_HZ), 0.2 * 1.02)
        self.assertLess(abs(move[1, 0] - move[0, 0]), 1e-3)       # starts from rest

    def test_joint_limits_keep_a_margin(self):
        q = HOME.copy()[None, :].repeat(3, axis=0)
        self.assertEqual(fs.limit_problems(q, "x"), [])
        q[1, 0] = np.radians(165)                                  # A1 limit 170, margin 10
        self.assertTrue(any("A1" in p for p in fs.limit_problems(q, "x")))


class PlanTests(unittest.TestCase):
    phases = [sweep(0.1), sweep(0.1)]

    def test_robot_at_the_start_needs_no_approach(self):
        segments = fs.build_plan(HOME, self.phases, labels=["a", "b"], gripper_after={"b": "close"})
        self.assertEqual([s.label for s in segments], ["a", "b"])
        self.assertEqual([s.gripper_after for s in segments], [None, "close"])

    def test_a_small_gap_is_closed_with_an_approach_and_a_big_one_is_refused(self):
        near = fs.build_plan(HOME + 0.1, self.phases, labels=["a", "b"])
        self.assertTrue(near[0].label.startswith("Avvicinamento"))
        np.testing.assert_allclose(near[0].q[-1], self.phases[0][0], atol=1e-9)
        with self.assertRaisesRegex(StageError, "away from where the path starts"):
            fs.build_plan(HOME + 0.6, self.phases, labels=["a", "b"])

    def test_a_path_near_a_joint_limit_is_refused(self):
        risky = [sweep(np.radians(170) - HOME[0] - 0.05 + 0.0)]
        with self.assertRaisesRegex(StageError, "refused"):
            fs.build_plan(HOME, risky, labels=["a"])

    def test_vmax_above_the_ceiling_is_refused(self):
        with self.assertRaises(StageError):
            fs.build_plan(HOME, self.phases, vmax=0.5, labels=["a", "b"])

    def test_nine_phases_get_the_pick_and_place_gripper_events(self):
        segments = fs.build_plan(HOME, [sweep(0.02) for _ in range(9)])
        events = {s.label: s.gripper_after for s in segments if s.gripper_after}
        self.assertEqual(events, {"Avvicinamento": "open", "Chiusura pinza": "close", "Apertura pinza": "open"})

    def test_description_lists_every_segment(self):
        text = "\n".join(fs.describe(fs.build_plan(HOME, self.phases, labels=["a", "b"]), HOME))
        self.assertIn("a ", text)
        self.assertIn("total", text)


class GuardTests(unittest.TestCase):
    base = dict(q_meas=HOME, q_time=100.0, session=fs.COMMANDING_ACTIVE, mode=0, start_mode=0, q_cmd=HOME, state_fresh=True)

    def check(self, now=100.1, **override):
        return fs.guard(now, **{**self.base, **override})

    def test_all_good(self):
        self.assertIsNone(self.check())

    def test_each_stop_condition(self):
        self.assertIn("joint states stopped", self.check(now=101.0))                            # stale
        self.assertIn("joint states stopped", self.check(q_meas=None))
        self.assertIn("enabling switch", self.check(session=2))                                 # left COMMANDING_ACTIVE
        self.assertIn("operating mode changed", self.check(mode=2))                              # T1 -> AUT
        self.assertIn("differ by", self.check(q_cmd=HOME + 0.2))                                # tracking error
        self.assertIsNone(self.check(session=None, state_fresh=False, start_mode=None))         # mock hardware: no FRI state

    def test_missing_state_message_is_ignored_only_when_it_was_never_there(self):
        self.assertIn("enabling switch", self.check(session=0, state_fresh=True))
        # started with FRI state, then /lbr/state stops: session and mode are unchecked, so stop
        self.assertIn("/lbr/state stopped", self.check(state_fresh=False))
        self.assertIn("/lbr/state stopped", self.check(session=2, mode=2, state_fresh=False))


class FakeRobot:
    """Robot that answers at once: joints at HOME, FRI state only if ``session`` is given."""

    def __init__(self, session=None, mode=0):
        self.q, self.session, self.mode, self.start_mode, self.log = HOME.copy(), session, mode, None, []

    def spin_until(self, cond, timeout):
        return cond()

    def has_fri_state(self):
        return self.session is not None

    def close(self):
        pass


class StageTests(unittest.TestCase):
    def test_dry_run_plans_without_ros_and_writes_a_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "p.npz"
            np.savez(path, **{f"phase_{i}": sweep(0.02) for i in range(9)})
            report = fs.run(path=str(path), dry_run=True, out_dir=tmp)
            self.assertTrue(report.data["dry_run"])
            self.assertFalse(report.data["confirmed"])
            self.assertEqual(len(report.data["segments"]), 9)
            self.assertTrue((Path(tmp) / "real_robot_execute.json").exists())

    def run_fake(self, robot, **kwargs):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "p.npz"
            np.savez(path, phase_0=sweep(0.02))
            return fs.run(path=str(path), out_dir=tmp, robot_factory=lambda: robot, ask=lambda _: "no", **kwargs)

    def test_no_fri_state_is_refused_unless_mock_hardware(self):
        with self.assertRaisesRegex(StageError, "no /lbr/state"):
            self.run_fake(FakeRobot(session=None))
        with self.assertRaisesRegex(StageError, "aborted by the operator"):       # reaches the MOVE question
            self.run_fake(FakeRobot(session=None), mock_hardware=True)

    def test_aut_still_needs_aut_with_fri_state(self):
        with self.assertRaisesRegex(StageError, "AUT"):
            self.run_fake(FakeRobot(session=fs.COMMANDING_ACTIVE, mode=2), mock_hardware=True)

    def test_without_ros_a_real_run_fails_clearly(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "p.npz"
            np.savez(path, phase_0=sweep(0.02))
            try:
                import rclpy  # noqa: F401
                self.skipTest("ROS 2 is available here: this test is for machines without it")
            except ImportError:
                with self.assertRaisesRegex(StageError, "ROS 2"):
                    fs.run(path=str(path), out_dir=tmp)


if __name__ == "__main__":
    unittest.main()
