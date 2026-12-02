# Large-range Cartesian control (lbr-stack twist_controller)

`cartesian_jog` moves the real iiwa 7's tool centre point (the flange) in Cartesian space, over a larger range than
the mirror window. It does not use the twin or the mirror.

lbr-stack's own `twist_controller` turns a TCP velocity into joint positions every 10 ms. It does that on your computer,
with a damped pseudo-inverse of the KDL Jacobian. It does not look at joint limits or singular configurations, so the
window adds a safety supervisor on top.

## What the supervisor does

- **Look-ahead check every 20 ms.** The commanded TCP velocity is mapped to joint velocities, with the same damped
  pseudo-inverse as the controller, and the joints are predicted 0.4 s ahead. The prediction must stay within three
  limits:

  | Limit | Default |
  | --- | --- |
  | distance to every joint limit | ≥ 15° |
  | σpos, smallest singular value of the position Jacobian (arm singularity) | ≥ 0.06 m/rad |
  | σ, smallest singular value of the full Jacobian, rotation rows × 0.3 m (wrist singularity) | ≥ 0.05 |

  If the prediction breaks one of them and is worse than now, the velocity is set to zero and the window says why. A
  move that gets away from the limit is always allowed, so you can always back out.
- **Joint speed cap, 10°/s.** Close to a singular configuration a small TCP velocity needs fast joints: at A6 ≈ −2°,
  a 2°/s tool rotation about y asks 9–12°/s of A3, and the 10°/s setting would ask 60°/s. If the predicted joint speed
  is above the cap, the whole twist is scaled down (same direction) and the window says "slowed to N %".
- **Exact Jacobian.** The supervisor uses PyBullet's geometric Jacobian on the twin's model, not finite differences.
  Finite differences made σ jitter by about 3·10⁻⁴, so near the threshold "worse than now" flipped at random and the
  window alternated between moving and BLOCKED.
- **Whole-line check before Go.** A Go move is first simulated along the whole straight line, as the controller would
  run it. If it would break a limit anywhere, it is refused, with the percentage of the line where that happens.
- **Stops.** The velocity also becomes zero when the joint states stop, when the FRI session leaves
  COMMANDING_ACTIVE, and on STOP or Esc.

## Use

1. Start the driver and LBRServer as for the mirror (`docs/mirror.md`, steps 1–3). The mirror must be **disarmed**.
2. Open the window:

   ```bash
   source ~/medrob_iiwa_kit/scripts/env.sh
   ros2 run medrob_lab_demos cartesian_jog          # robot domain 30
   ```

3. Press **Switch to Cartesian (twist_controller)**. This loads the twist controller and activates it in place of the
   mirror's joint-position controller. In AUT the window first asks for confirmation: the robot then moves as soon as
   you hold a button, without the enabling switch.
4. Move the robot:
   - **Hold** ±X, ±Y or ±Z (robot base frame) or ±Rx, ±Ry or ±Rz (about the tool's own axes); release to stop. Speed:
     5–40 mm/s and 2–10°/s; the window starts at 5 mm/s and 2°/s.
   - Or enter an offset in mm (up to ±300 per axis), press **Check**, then **Go**. The TCP follows a straight line and
     keeps its orientation.
   - Motion also stops when the window loses focus.
5. Press **Back to joint position (mirror)** before you use the mirror again. The window stops, waits until the arm is
   still, gives the joint-position controller the current pose and only then switches (see below). Then align ([a])
   and arm the mirror as usual.

### Why "Back to joint position" hands the pose over first

lbr-stack's joint-position controller keeps the last `/lbr/command/joint_position` message it received, also while
it is inactive, and does not clear it when it is activated again. After the mirror is disarmed, that message is the
pose from before the Cartesian moves. A plain controller switch would therefore command a jump back to that pose in
one 10 ms cycle. On the mock: 30 mm of Cartesian motion, then a plain switch, made the joints jump 5.7° and the TCP
29.6 mm. The window instead sends the current measured pose to that topic first; the same test then gives 0.00°.

Each session writes a CSV to `~/medrob_iiwa_kit/logs/cartesian_jog/`, at 50 Hz: time, joints, TCP, commanded twist
and status.

The window shows:
- the TCP position;
- every joint angle and its distance to the limit;
- σpos and σ;
- the FRI session and the operating mode (T1 / AUT);
- whether the mirror is armed;
- the active controllers.

## Tested on 2026-11-24 (lbr-stack mock hardware with FRI state, `scripts/twist_mock.sh`)

| Test | Result |
| --- | --- |
| Line checks | 100 mm in y, 150 mm in x and a 269 mm diagonal passed. 250 mm down was refused at 38%: A4 would reach its 15° margin |
| A 112 mm diagonal line, executed | 8.2 s; end error 0.43 mm; at most 0.01 mm off the line; orientation unchanged |
| Holding a jog towards the base at 40 mm/s | blocked by the wrist σ threshold; moving back out was allowed (slowed by the joint speed cap) |
| Switching back after 30 mm of Cartesian motion | plain switch: the joints jumped 5.7°; with the hand-over: 0.00° |
| The window itself (scripted clicks: Switch, hold +Z 2 s, Back) | +Z moved 9.9 mm at 5 mm/s, stopped on release, switched back with 0.00° |

Scripts: `scripts/test_cartesian_jog_mock.py`, `scripts/test_cartesian_handover_mock.py`,
`scripts/cartesian_jog_gui_smoke.py`.

The arm's usual start pose `[0, 25, 0, 90, 0, 0, 0]°` has A6 = 0. That is close to a wrist singularity: σ is only
0.068 there. Tilt the tool (Rx or Ry) to move A6 away from 0° before long moves.

## First run on the real robot

At the robot pose of 2026-11-24 16:20, `[56.2, 24.6, −8.7, −90.7, 36.3, −2.2, −101.8]°`, σ is 0.041: below its
threshold, so only the directions that raise σ are free. In 4 s of holding at 5 mm/s or 2°/s, the supervisor gives:

| Free | Blocked from the start |
| --- | --- |
| +X, +Y, −Z, +Rx, −Rx, −Ry, −Rz | −X, −Y, +Z, +Ry, +Rz |

Holding **+Rx** for 4 s turns A6 from −2.2° to −13.5° and raises σ to 0.051, above the threshold; after that every
direction is free. Suggested order:

1. Disarm the mirror (SPACE in the mirror window). The Cartesian window must show "mirror not armed".
2. Press **Switch to Cartesian** and confirm the AUT question.
3. Speed 5 mm/s, 2°/s. Hold **+Rx** for 1–2 s and release. Check that the robot turned slowly and stopped on release.
4. Hold +Rx for about 4 s more, until σ shows ≥ 0.05.
5. Hold +X for 2 s (10 mm), then −X back.
6. Enter Z +30, press **Check**, then **Go**.
7. Press **Back to joint position**. The message must say "the joints moved 0.0x° at the switch".
