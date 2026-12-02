import math

import numpy as np
import pytest

from medrob_lab_demos.mirror_core import MirrorFilter, MirrorLimits

HOME = np.array([0.0, 0.3, 0.0, -1.2, 0.0, 0.8, 0.0])


def run(f, q_sim_fn, seconds):
    out = []
    n = int(seconds * f.lim.rate_hz)
    for k in range(n):
        out.append(f.tick(q_sim_fn(k * f.lim.dt)))
    return out


def test_step_respects_velocity_acceleration_and_settles_without_overshoot():
    lim = MirrorLimits()
    f = MirrorFilter(lim)
    f.arm(HOME, HOME)
    goal = HOME.copy()
    goal[3] += 0.3
    res = run(f, lambda t: goal, 6.0)
    q = np.array([r.command for r in res])
    v = np.array([r.velocity for r in res])
    assert np.max(np.abs(v)) <= lim.max_vel + 1e-9
    acc = np.diff(np.vstack([np.zeros(7), v]), axis=0) / lim.dt
    assert np.max(np.abs(acc)) <= lim.max_acc + 1e-6
    assert abs(q[-1, 3] - goal[3]) < 1e-3
    assert np.max(q[:, 3]) <= goal[3] + 2e-3          # at most a 2 mrad overshoot
    assert np.max(np.abs(q[:, [0, 1, 2, 4, 5, 6]] - HOME[[0, 1, 2, 4, 5, 6]])) < 1e-12


def test_box_and_joint_limits_clamp_the_goal():
    lim = MirrorLimits(box=0.2)
    f = MirrorFilter(lim)
    f.arm(HOME, HOME)
    far = HOME + 1.0
    res = run(f, lambda t: far, 10.0)
    assert res[-1].clamped
    assert np.max(np.abs(res[-1].command - HOME)) <= 0.2 + 1e-9
    near_limit = HOME.copy()
    near_limit[1] = math.radians(110.0)                  # A2 limit is 120 deg, margin 5 deg -> 115 deg
    f2 = MirrorFilter(MirrorLimits(box=0.35))
    f2.arm(near_limit, near_limit)
    res = run(f2, lambda t: near_limit + np.array([0, 0.3, 0, 0, 0, 0, 0]), 10.0)
    assert res[-1].command[1] <= math.radians(115.0) + 1e-9


def test_absolute_mode_refuses_unaligned_twin_and_relative_mode_maps_increments():
    f = MirrorFilter(MirrorLimits(), mode="absolute")
    with pytest.raises(ValueError, match="not aligned"):
        f.arm(HOME, HOME + np.array([0, 0, 0, 0.2, 0, 0, 0]))
    g = MirrorFilter(MirrorLimits(), mode="relative")
    sim0 = HOME + 0.5
    g.arm(HOME, sim0)
    res = run(g, lambda t: sim0 + np.array([0.1, 0, 0, 0, 0, 0, 0]), 5.0)
    assert abs(res[-1].command[0] - (HOME[0] + 0.1)) < 1e-3


def test_stale_input_decelerates_to_a_stop_within_braking_distance():
    lim = MirrorLimits()
    f = MirrorFilter(lim)
    f.arm(HOME, HOME)
    goal = HOME + np.array([0.3, 0, 0, 0, 0, 0, 0])
    run(f, lambda t: goal, 1.0)
    moving = f.v_cmd[0]
    assert moving > 0.1
    q_at_loss = f.q_cmd[0]
    res = run(f, lambda t: None, 2.0)
    assert all(r.holding for r in res)
    assert abs(res[-1].velocity[0]) < 1e-9
    assert res[-1].command[0] - q_at_loss <= moving ** 2 / (2 * lim.max_acc) + lim.max_vel * lim.dt + 1e-6


def test_sine_tracking_lag_is_bounded():
    lim = MirrorLimits()
    f = MirrorFilter(lim)
    f.arm(HOME, HOME)
    amp, freq = 0.15, 0.2                                # 0.19 rad/s peak, below max_vel
    res = run(f, lambda t: HOME + np.array([0, 0, 0, amp * math.sin(2 * math.pi * freq * t), 0, 0, 0]), 10.0)
    q = np.array([r.command[3] for r in res]) - HOME[3]
    assert np.max(np.abs(q)) > 0.8 * amp                   # follows most of the amplitude
    assert np.max(np.abs(q)) <= amp + 1e-3


def test_rejects_unsafe_parameters_and_robot_near_limits():
    with pytest.raises(ValueError):
        MirrorFilter(MirrorLimits(max_vel=2.0))
    with pytest.raises(ValueError):
        MirrorFilter(MirrorLimits(lowpass_tau=0.0))
    f = MirrorFilter(MirrorLimits())
    q = HOME.copy()
    q[0] = math.radians(168.0)
    with pytest.raises(ValueError, match="joint limit"):
        f.arm(q, q)


def test_cartesian_speed_cap_on_an_extended_arm():
    from medrob_lab_demos.mirror_core import iiwa7_points
    lim = MirrorLimits(box=0.35, max_vel=0.5, max_acc=2.0, max_tcp_speed=0.2)
    f = MirrorFilter(lim)
    stretched = np.array([0.0, 1.0, 0.0, -0.3, 0.0, 0.3, 0.0])    # arm reaching far out
    f.arm(stretched, stretched)
    goal = stretched + np.array([0.35, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0])
    res = run(f, lambda t: goal, 6.0)
    q = np.array([r.command for r in res])
    pts = np.array([iiwa7_points(x) for x in q])
    speed = np.linalg.norm(np.diff(pts, axis=0), axis=2).max(axis=1) / lim.dt
    assert speed.max() <= 0.2 + 1e-6
    assert any(r.tcp_limited for r in res)


def test_fk_reach_matches_iiwa7_geometry():
    from medrob_lab_demos.mirror_core import iiwa7_points
    up = iiwa7_points(np.zeros(7))
    assert np.allclose(up[:, :2], 0.0, atol=1e-9)
    assert np.allclose(up[:, 2], [0.74, 1.14, 1.266], atol=1e-9)    # straight up: 0.34+0.40, +0.40, +0.126


def test_jittery_ticks_keep_wall_clock_velocity_within_limit():
    rng = np.random.default_rng(0)
    lim = MirrorLimits()
    f = MirrorFilter(lim)
    f.arm(HOME, HOME)
    goal = HOME + np.array([0.3, 0, 0, 0.3, 0, 0, 0])
    q_prev = f.q_cmd.copy()
    worst = 0.0
    for _ in range(800):
        dt = float(rng.uniform(0.004, 0.016))             # timer jitter around the 10 ms period
        res = f.tick(goal, dt)
        eff = min(dt, 2.0 * lim.dt)
        worst = max(worst, float(np.max(np.abs(res.command - q_prev))) / eff)
        q_prev = res.command
    assert worst <= lim.max_vel + 1e-9
