# Tutorial: hand-eye calibration of the lab cell (KUKA iiwa 7 + RealSense camera)

For students of the MedRob lab. In about one hour you will find where the lab camera is in the robot's coordinate
frame. You need this before the robot can grasp an instrument that the camera sees.

This version (2026-12-03) includes what we learned in the first full calibration of the real cell: the real size of
the board's squares, poses where the arm hides the board, and the rule for restarting the robot driver. Section 7
shows the numbers of that run, so you can compare yours.

## 1. What you will get

The camera sees an instrument at pixel (u, v), and the depth image says the instrument is 0.62 m away. That gives a
point in the **camera's** frame. The robot needs that point in **its own** base frame. The link between the two frames
is a 4×4 homogeneous transform, `T_base_camera`:

```
p_base = T_base_camera · p_camera        (points as [x, y, z, 1])

T_base_camera = [ R  t ]     R: 3×3 rotation (camera axes in base coordinates)
                [ 0  1 ]     t: camera position in the base frame (m)
```

- Base frame: `lbr_link_0`, the robot's base.
- Camera frame: `camera_color_optical_frame`, the colour camera. x points right in the image, y down, z forward along
  the optical axis.

This set-up is called **eye-to-hand**: the camera is fixed on a stand, and the calibration board is fixed on the robot's
flange. The robot moves the board to about 18 poses in front of the camera, and the program finds the one camera pose
that explains all the views at once.

## 2. The set-up

| Part | In the lab |
| --- | --- |
| Robot | KUKA LBR iiwa 7 R800. The controller runs the `LBRServer` application (FRI 1.16) |
| Network | Ethernet from your laptop to the controller's X66 port. Laptop 192.168.10.11, controller 192.168.10.10 |
| Camera | Intel RealSense (D456 or D435) on a stand about 0.7 m above the table, looking down. **USB 3 port of the laptop**, not through a hub or dock |
| Board | 3D-printed chessboard, **5 × 7 squares** (4 × 6 = 24 inner corners), all four corner squares black. Designed with 21 mm squares, but the print is about 2 % larger: **21.45 mm** (section 5). It is fixed flat on the flange with one screw, printed side towards the arm. The board file `config/board_chessboard_5x7_21mm.json` already uses 21.45 mm |
| Software | ROS 2 Humble, lbr-stack (the FRI driver), `realsense2_camera`, and this repository |

The frames used in this tutorial:

```
            lbr_link_0 (robot base) ──T_base_camera──▶ camera_color_optical_frame
                 │                                         │
   joint angles  │ T_base_flange (forward kinematics)      │ T_camera_board (seen in the image)
                 ▼                                         ▼
            lbr_link_ee (flange) ──────T_flange_board────▶ board
```

The calibration has two unknowns: `T_base_camera` (the result you want) and `T_flange_board` (where exactly the board
sits on the flange). Both are solved together.

## 3. Safety rules

- **Use T1 unless your supervisor tells you otherwise.** In T1 the robot moves only while you hold the enabling switch
  and Start on the smartPAD. Let go and it stops. **Work in pairs:** one person holds the smartPAD, the other types
  and clicks on the laptop.
- In AUT the robot moves **without** the enabling switch. The scripts refuse to move in AUT unless you add `--aut`.
  Every time they show a warning, ask you to type `y`, and count down 3 s. Use AUT only with your supervisor's permission.
- Before any motion: nobody within reach of the arm, and the emergency stop within *your* reach. Take the tray,
  instruments, smartPAD and cables at least 30 cm away from the robot.
- How to stop: release the enabling switch (T1); press `q` in the program window or Ctrl-C in its terminal; press the
  STOP key on the smartPAD; or hit the emergency stop.
- **Do not touch the camera** after it has been fixed. If the camera moves, the calibration is no longer valid.

## 4. Install (once per computer)

Ubuntu 22.04 with ROS 2 Humble.

```bash
# 1. The robot-control kit: lbr-stack for FRI 1.16 and the Cartesian jog window (10-20 minutes)
git clone https://github.com/jackysqing-max/medrob-iiwa-kit.git ~/medrob_iiwa_kit
cd ~/medrob_iiwa_kit && bash scripts/install.sh

# 2. The RealSense camera node and the Python packages for board detection
sudo apt install ros-humble-realsense2-camera
python3 -m pip install --user "opencv-python>=4.7,<4.12" "numpy<2"

# 3. This repository
git clone https://github.com/jackysqing-max/iiwa-d456-calibration.git ~/iiwa_calibration
```

Network to the robot (once):

```bash
bash ~/medrob_iiwa_kit/scripts/setup_network.sh       # gives your Ethernet port 192.168.10.11 and pings the controller
sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp   # only if it says the firewall is on
```

**In every terminal** of this tutorial, run these four lines first:

```bash
export LBR_WS=~/medrob_iiwa_kit/lbr_stack     # where the kit built lbr-stack
source ~/iiwa_calibration/env.sh              # ROS 2, lbr-stack, Fast DDS profile for large images
export ROS_DOMAIN_ID=30                       # the kit's robot domain; every program must use the same one
cd ~/iiwa_calibration
```

## 5. Before you start

- [ ] **Measure the board.** Lay a ruler along the long side of the pattern and measure from the outer edge of the
      first square to the outer edge of the seventh. On the lab plate this is about **150 mm** (21.45 mm squares). A
      printed board often differs from its design by 1–3 %, and the calibration notices: on 2026-12-03 the design size,
      21.0 mm, gave a pixel error twice as large and a verdict of CHECK instead of GOOD. Measuring 7 squares at once
      makes the ruler's ±0.5 mm small. If you get another value, divide it by 7 and add `--square-mm <value>` to
      `board_view.py` and `handeye_collect.py` (or make your own board file).
- [ ] The board is screwed tight and flat: put it on the table, there must be no gap under its edges.
- [ ] The camera is fixed and sees the table. Nothing else in view looks like a chessboard (for example a printed board
      lying on the floor).
- [ ] No other program is using the camera (`realsense-viewer`, a preview window) or the robot (the kit's mirror windows).
      Only one driver can run at a time.

## 6. Step by step

Each step says which terminal to use. Give each terminal a name, so you know which is which:

```bash
PS1="\[\e]0;R driver\a\]${PS1#*\\a\\]}"       # this terminal's window is now called "R driver"
```

### Step 1. Driver and LBRServer (terminal R)

```bash
ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7
```

It prints `Awaiting robot heartbeat` once per second. That is normal: **the driver must run before LBRServer**.

On the smartPAD: Applications → `LBRServer`, then in the dialogs choose `10` (ms), `192.168.10.11`,
`POSITION_CONTROL`, `POSITION`. In T1, hold the enabling switch and Start (and keep holding them whenever the robot
has to move); in AUT, press Start once.

**Wait for this line in terminal R** before you go on (it comes a few seconds after LBRServer starts):

```
Configured and activated lbr_joint_position_command_controller
```

Programs started before it cannot move the robot. Check the state in another terminal:

```bash
ros2 topic echo --once /lbr/state
```

You should see `session_state: 4` (COMMANDING_ACTIVE). `operation_mode` is 0 in T1 and 2 in AUT.

> **The restart rule.** The driver does not survive the end of an LBRServer session. Every time LBRServer stops (STOP
> key, enabling switch released in T1, operating mode changed between T1 and AUT, application ended), do this, in this
> order:
> 1. Ctrl-C in terminal R, and start the driver again (same command);
> 2. wait for `Awaiting robot heartbeat`;
> 3. start LBRServer on the smartPAD again;
> 4. wait for `Configured and activated lbr_joint_position_command_controller`.
>
> A driver that needs a restart often still looks alive and keeps publishing the last joint angles, but the robot does
> not follow it. Terminal R shows one of these lines:
> - `LBR left COMMANDING_ACTIVE. Please re-run lbr_bringup`
> - `LBR in session state idle, exiting`
> - `Awaiting 'COMMANDING_WAIT' state. Current state 'IDLE'.` (repeated)
>
> If you start LBRServer while an old driver is still running, the smartPAD reports
> `Timeout before FRI connection quality reached GOOD`: restart the driver, then LBRServer.

### Step 2. Camera (terminal C)

```bash
scripts/camera.sh
```

In its output, look for `Device USB type: 3.2`. If it says `2.1`, the depth stream will stall: plug the camera into
another USB 3 port of the laptop (marked SS) and start again.

The camera publishes a colour image of 1280×720 and a depth image aligned to it, at 15 Hz.

### Step 3. Camera check (terminal D, robot not moving)

The camera should see the empty table, with the arm out of the middle of the image.

```bash
python3 scripts/camera_check.py
```

It measures the frame rates and fits a plane to the table in the depth image. It should end with
`camera check: OK`. If it prints `WARNINGS`, each warning says what to do. A warning about the plane noise (for example
`plane RMS 3.27 mm (expected about 1.11 mm)`) does not stop the calibration, which uses only the colour image for the
board. (The noise reference is computed for a D456; on a D435 the plane noise can be about twice the "expected" value,
which is fine.)

### Step 4. Find a good start pose (terminals D and J, or the smartPAD)

Terminal D shows what the camera sees, with the board detection:

```bash
python3 scripts/board_view.py --board config/board_chessboard_5x7_21mm.json --near 0.4 --far 0.8
```

What you are looking for:
- the flange points roughly down and the board faces up, about 25 cm above the table, over the area where the
  instruments lie, **0.42–0.55 m from the camera**;
- the board points away from the robot base (turn it with ±Rz, that is joint A7), so the arm does not hide it;
- the board is tilted by 10–20° (a board seen exactly face-on gives a less certain tilt);
- every joint is well away from its limit, especially A6 (the planner needs room to tilt the board).

The frame of the board-view window turns **green** and shows `GOOD START POSE`: all 24 corners seen, 0.4–0.8 m
from the camera, viewing angle below 30°, board not at the image border.

For reference, the start pose of 2026-12-03 (camera at x 0.05, y 0.52, z 0.69 m in the robot base) was
**A1…A7 = 56.1°, 46.1°, −5.5°, −72.6°, 6.2°, 59.5°, 90.2°**: board 0.44 m from the camera, viewing angle 19°. If the camera is
still in that place, you can jog the axes straight to these angles.

There are two ways to move the robot there.

**A. The Cartesian jog window on the laptop** (LBRServer running, step 1 done). Terminal J:

```bash
source ~/medrob_iiwa_kit/scripts/env.sh
ros2 run medrob_lab_demos cartesian_jog
```

1. Press **Switch to Cartesian** (in AUT, confirm). Nothing moves before this switch.
2. Choose a speed: `5 mm/s, 2°/s` is the default; `20 mm/s, 6°/s` is fine for larger moves.
3. Hold **+Rx** for 1–2 s to see that it moves and stops when you release. If joint A6 is close to 0°, hold +Rx for
   about 4 s more: A6 = 0° is a wrist singularity.
4. Move the robot to the start pose. The window refuses to move a joint closer than 15° to its limit and shows, for
   example, `BLOCKED: A6 within 14° of its limit`: move in another direction, or use way B.
5. Press **Back to joint position**. It hands the current pose to the joint controller before it switches, so the
   robot does not jump. Close the jog window.

**B. The smartPAD in T1** (often faster for large changes). Stop LBRServer, jog the axes with the smartPAD's jog keys
while you hold the enabling switch, then follow the restart rule of step 1: restart the driver, start LBRServer, wait
for `Configured and activated lbr_joint_position_command_controller`.

When the board-view window is green, press `q` in it.

### Step 5. Plan the poses (terminal H, robot not moving)

```bash
python3 scripts/handeye_collect.py --board config/board_chessboard_5x7_21mm.json --dry-run
```

It checks the board at the start pose, then plans about 18 poses around it and prints them. It moves nothing. Check:

- the start pose line says `24 corners`, about 0.42–0.55 m from the camera;
- 16–19 poses;
- `lowest flange height` is at most 8 cm below the start.

**Poses where the arm would hide the board.** If an earlier calibration exists (`config/handeye_current.json`), the
planner uses it to predict, for every pose, whether the arm comes between the camera and the board (the links are
modelled as cylinders with rounded ends). It first checks that the earlier calibration still predicts the board it sees
now. Then it prints, for example (2026-12-03):

```
line-of-sight check with config/handeye_current.json (board 1 mm from its prediction): start pose clearance +1.6 cm
```

A pose that would hide the board is tried again with a smaller tilt (70 %, then 50 %); its label then ends with, for
example, `(0.5 x tilt x+5 y-20 spin -20)`. If even that is hidden, the pose is listed as `skipped`. If the camera or the
board has moved since the earlier calibration, the planner says `does not match this view` and plans without the check.
For a first calibration there is no earlier one: watch the collection, and if the arm covers the board in many poses,
turn the board further away from the base (±Rz) and start again from step 4.

### Step 6. Collect (terminal H, ⚠ the robot moves, about 2 minutes)

```bash
python3 scripts/handeye_collect.py --board config/board_chessboard_5x7_21mm.json          # T1
python3 scripts/handeye_collect.py --board config/board_chessboard_5x7_21mm.json --aut    # AUT
```

- **T1:** the smartPAD person holds the enabling switch and Start **first**; then the laptop person answers `y`.
  Keep holding until the robot is back at the start pose. (If the robot does not follow the commands, the program
  stops after 0.08 rad of tracking error.)
- **AUT:** read the warning, type `y`, and wait for the 3 s countdown.

The robot visits each pose: it tilts the board by up to 20°, turns it by up to 45° about its normal, and shifts it by
4–8 cm. At each pose it waits 1 s and averages the corners over 5 frames. Each pose prints a line; normal is

```
  pose  3: 24 corners, 0.47 m, view 16 deg, PnP rms 0.21 px, jitter 0.05 px
```

with `PnP rms` 0.1–0.35 px and `jitter` below 0.25 px. When part of the board is hidden (by the arm, or by a
reflection), the detector can put corners on the wrong squares; on 2026-12-03 one pose gave a PnP rms of 17.5 px and
a jitter of 125 px. Such a capture is refused: the line says `skipped (corners do not fit a flat board ...)`. A few
skipped poses are fine; you need at least 10. At the end the robot returns to the start pose and prints `samples in results/handeye_<time>: N of
M poses`.

The program also stops by itself if the operating mode changes, FRI drops, or the robot does not follow (more than
0.08 rad tracking error). **If it stopped:**
1. Follow the restart rule of step 1 (driver, then LBRServer).
2. Continue the collection. The poses already collected are kept:
   ```bash
   python3 scripts/handeye_collect.py --resume results/handeye_<time>        # add --aut in AUT
   ```

### Step 7. Solve (terminal H, robot not moving)

```bash
python3 scripts/handeye_solve.py results/handeye_<time>
```

Compare its output with this table:

| Output | Good | What it means |
| --- | --- | --- |
| `verdict` | GOOD | all checks below passed |
| `samples used` | ≥ 10 | poses where all 24 corners were found (a bad pose is removed as an outlier) |
| `pixel RMS` | ≤ 0.6 px | how far the predicted corners are from the detected ones, over all poses |
| `leave-one-out: board centre error` | median ≤ 2.5 mm, max ≤ 6 mm | solve without one pose, predict that pose; a loose board or a moved camera shows up here |
| `camera 1-sigma` | ≤ 1.5 mm per axis | statistical uncertainty of the camera position |
| `flange orientations span` | ≥ 25° | the board was seen from different enough angles |
| `board` | your measured size | the square size used |
| depth bias on the board | a few mm | the depth camera agrees with the colour-image geometry (reported only) |

**If the verdict is CHECK because of the pixel RMS**, and the depth bias is large (the solver then prints a `hint:`
line), the square size is probably wrong. Find the size that fits best:

```bash
python3 scripts/square_scan.py results/handeye_<time>
```

It solves the same data for a range of square sizes (in a few seconds) and prints the pixel RMS for each. The robot's
motion is exact in metres, so only the true size makes all views agree. On 2026-12-03:

```
   21.00 mm: pixel RMS 0.616 px, depth bias +14.2 mm, samples 16/18
   21.40 mm: pixel RMS 0.299 px, depth bias  +5.5 mm, samples 17/18
   21.50 mm: pixel RMS 0.305 px, depth bias  +3.3 mm, samples 17/18
lowest pixel RMS: 0.299 px at 21.40 mm (parabola through the 3 nearest: 21.44 mm), +2.1 % ...
```

Check the size with a ruler (section 5), then solve again with it. The collected data stays as it is:

```bash
python3 scripts/handeye_solve.py results/handeye_<time> --square-mm 21.45
```

If the verdict is GOOD, make it the calibration that every other program uses (add the same `--square-mm` if you used
it):

```bash
python3 scripts/handeye_solve.py results/handeye_<time> --install      # -> config/handeye_current.json
```

The solve folder `results/handeye_<time>/solve_<time>/` contains:
- `handeye.json` with `T_base_color_optical` (the 4×4 `T_base_camera` above), `T_base_camera_link` (the same pose for
  ROS's `camera_link` frame), `T_flange_board`, the board size, the intrinsics and the quality numbers;
- `summary.txt`;
- `overlay_detected_green_model_red.jpg`: detected corners in green, corners predicted by the calibration in red. They
  should sit on top of each other.

If the verdict is not GOOD for another reason:

| Likely cause | What to do |
| --- | --- |
| too few usable poses | the arm hides the board: turn the board further away from the base (±Rz), back to step 4 |
| large leave-one-out error | the board moved or the camera was touched: fix it, back to step 4 |
| large pixel RMS, normal depth bias | glare, blur or a warped board: change the tilt to avoid the lamp's reflection, check the board is flat |
| small orientation span | the start pose is near a joint limit, so many poses were rejected: choose a more relaxed start pose |

### Step 8. Verify on new poses (terminal H, ⚠ the robot moves, about 1 minute)

```bash
python3 scripts/handeye_verify.py --move           # add --aut in AUT
```

As in step 6: in T1, hold the enabling switch and Start first, then answer `y`.

The robot moves the board to 6 poses that were **not** used for the calibration (larger tilts, up to 25°, and turns
up to 70°). The same line-of-sight check as in step 5 makes a pose smaller or skips it when the arm would hide the
board. For each pose the program predicts where the board should be and compares it with where the camera sees it.
Good: board-centre error **median ≤ 3 mm, max ≤ 6 mm**.

A live check, with the robot not moving:

```bash
python3 scripts/handeye_verify.py
```

The yellow robot skeleton and the red predicted board are drawn from the calibration. They must lie on the real robot
and board in the image. The terminal prints `board: model vs image 0.31 px, centre 0.7 mm` lines. Press `q` to quit.

### Step 9. An independent check with an instrument (optional, robot not moving)

Put an instrument flat on the table, in view but out of the robot's reach, and measure its length with a ruler.

```bash
python3 scripts/instrument_probe.py
```

Click both ends of the instrument. The program prints the distance between the two points and their base coordinates.
- The distance should match the ruler within 2–3 mm.
- z is the height above the robot's mounting surface: close to 0 if the instrument lies on the same table top as the
  robot base. In the lab cell on 2026-12-03 it was −15 to −20 mm.

Metal tips often have no depth (`no depth here`): click on the cloth right next to the tip instead.

### Step 10. Park the arm and shut down

1. Move the arm out of the camera's view of the table (way A or B of step 4), so the next program sees the table
   without the arm.
2. Press `q` in every program window.
3. Stop LBRServer on the smartPAD.
4. Press Ctrl-C in terminal R (driver), then in terminal C (camera).

Only one program can use the camera at a time: close the camera node before you start a recording program.

## 7. What a good run looks like (lab cell, 2026-12-03)

D456 camera, robot in AUT, start pose as in step 4, 21.45 mm squares.

| Step | Result |
| --- | --- |
| 3 camera check | colour and aligned depth at 14.99 Hz; warning about the plane noise (3.3 mm), no effect on the calibration |
| 5 plan | start: board 0.44 m from the camera, 24 corners, viewing angle 19°; 18 poses (1 rejected by the planner); lowest flange height −4.1 cm |
| 6 collect | 18 of 18 poses; one pose had the forearm in front of the board and gave a wrong detection (now refused at capture) |
| 7 solve | GOOD; 17 of 18 samples; pixel RMS 0.29 px; leave-one-out board centre median 0.46 mm, max 1.20 mm; camera 1-sigma 0.14 / 0.17 / 0.12 mm; orientation span 47°; depth bias +4.4 mm at 0.39–0.50 m |
| 7 repeat | a second, independent collection put the camera 0.8 mm (0.07°) from the first |
| 8 verify | 5 new poses (a sixth was not detected) and the start pose: board centre median 0.50 mm, max 1.82 mm; live check 0.33 px, 0.7 mm |
| result | camera at x 0.053, y 0.516, z 0.690 m in `lbr_link_0`, looking down at about 15° from vertical |

Your numbers should be of the same order. A pixel RMS above 0.5 px or a leave-one-out median above 1.5 mm is still
GOOD, but worth a second look (board size, flatness, reflections).

## 8. Using the result in your code

```python
import json
import cv2
import numpy as np

calib = json.load(open("/path/to/iiwa_calibration/config/handeye_current.json"))
T_base_cam = np.array(calib["T_base_color_optical"]["matrix"])   # 4x4, camera_color_optical_frame -> lbr_link_0
K = np.array(calib["K"])                                          # colour intrinsics used in the calibration
D = np.array(calib["D"])

def pixel_to_base(u, v, depth_image_mm):
    """Pixel (u, v) of the colour image + the aligned depth image (uint16, mm) -> point in lbr_link_0 (m)."""
    patch = depth_image_mm[int(v) - 2:int(v) + 3, int(u) - 2:int(u) + 3]
    valid = patch[patch > 0]
    if valid.size == 0:
        return None                                               # no depth here (shiny metal, too close, ...)
    z = float(np.median(valid)) / 1000.0
    xn, yn = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, D).reshape(2)   # normalised image coordinates
    p_cam = np.array([xn * z, yn * z, z, 1.0])
    return (T_base_cam @ p_cam)[:3]
```

- Use the depth image **aligned to colour** (`/camera/camera/aligned_depth_to_color/image_raw`). Its pixels match the
  colour image, and its values are the distance along the optical axis in mm.
- The D456 measured the board about 4 mm too far (depth bias in step 7). For grasping, a few millimetres matter less
  than the gripper's opening, but you can subtract the bias along the viewing ray if you need to.
- To make the camera pose available in ROS TF, run `bash results/handeye_<time>/solve_<time>/static_tf.sh`. It
  publishes `lbr_link_0 → camera_link`, and `realsense2_camera` already publishes `camera_link →
  camera_color_optical_frame`.
- The inverse, for drawing robot points into the image, is `T_cam_base = np.linalg.inv(T_base_cam)`.

**When to calibrate again:**
- the camera was moved or touched: from step 4;
- another camera is used: from step 2.

You do **not** need to calibrate again when the board is taken off and put back, or when you change the resolution
or the depth preset.

## 9. Troubleshooting

| What you see | Cause | Fix |
| --- | --- | --- |
| `Awaiting robot heartbeat` never stops | the controller's packets do not reach the driver | `ping 192.168.10.10`; LBRServer IP must be 192.168.10.11; firewall rule from section 4 |
| `UDP port 30200 is already in use` | another driver is running | close the kit's mirror windows or any other driver; only one at a time |
| smartPAD: `Timeout before FRI connection quality reached GOOD` | LBRServer was restarted while an old driver was still running | restart rule of step 1: driver first, then LBRServer |
| terminal R: `LBR left COMMANDING_ACTIVE. Please re-run lbr_bringup`, `LBR in session state idle, exiting`, or repeated `Current state 'IDLE'` | LBRServer stopped (STOP key, enabling switch released, mode change) | restart rule of step 1 |
| a program says the joint position controller is not active, right after LBRServer started | the controllers are activated a few seconds after the FRI session starts | wait for `Configured and activated lbr_joint_position_command_controller` in terminal R, then run it again |
| the jog window does not move the robot | you did not press **Switch to Cartesian**; or the driver needs a restart (lines above); or `BLOCKED: A6 within 14° of its limit` | press Switch to Cartesian; restart rule; move away from the joint limit, or use the smartPAD in T1 |
| joint commands do nothing after jogging | the Cartesian (twist) controller is still active | press **Back to joint position** in the jog window |
| `ros2` commands fail with `!rclpy.ok()` or `rcl node's context is invalid` | the ROS 2 command-line daemon was interrupted (for example by a Ctrl-C) | `ros2 daemon stop; ros2 daemon start`, then run the command again |
| `Device USB type: 2.1`, or depth frames stop | the camera is on USB 2 (hub, dock, or USB 2 cable) | USB 3 port of the laptop, original cable |
| `rs-enumerate-devices` finds no camera although it is plugged in | no permission for the USB device (udev rules) | `wget https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules`, `sudo cp 99-realsense-libusb.rules /etc/udev/rules.d/`, `sudo udevadm control --reload-rules && sudo udevadm trigger`, re-plug |
| programs do not see each other's topics | a terminal without `source env.sh`, or a different `ROS_DOMAIN_ID` | the four lines of section 4 in every terminal |
| board-view window never turns green | not all 24 corners visible, too close or too far, or seen too obliquely | follow the hints printed in the window |
| the board is found with the wrong number of corners | a second chessboard in view, or the wrong board file | remove other boards from view; use `config/board_chessboard_5x7_21mm.json` |
| in some poses the arm covers part of the board | the board points towards the base, or no earlier calibration for the line-of-sight check | turn the board away from the base (±Rz) at the start pose; such poses are skipped, you need 10 good ones |
| verdict CHECK with pixel RMS about 0.6 px and a `hint:` about the depth bias | the board's squares are not the size in the board file | `scripts/square_scan.py` and `--square-mm` (step 7) |

## 10. How it works (for the curious)

For every pose *i* the robot's forward kinematics gives `T_base_flange,i`, and the camera gives `T_camera_board,i`
from the 24 detected corners (perspective-n-point). The board is rigid on the flange and the camera is rigid on its
stand, so for every pose:

```
T_base_camera · T_camera_board,i  =  T_base_flange,i · T_flange_board
```

This is the classic `AX = ZB` (robot-world / hand-eye) problem. The solver:

1. gets starting values from OpenCV's classic solvers (`calibrateHandEye`, `calibrateRobotWorldHandEye`, seven
   methods), and keeps the start that reprojects best;
2. refines `T_base_camera` and `T_flange_board` together by minimising the **pixel** error of all corners of all poses
   (Levenberg-Marquardt with a robust loss). It projects through the robot's kinematics, the board model and the
   camera intrinsics;
3. reports the leave-one-out error: it solves again without each pose in turn, and checks how well that pose is
   predicted.

**Why the square size matters.** The camera measures the board's pose in units of the board's squares. If the squares
are 2 % larger than the board file says, every distance the camera reports is 2 % too short (0.44 m becomes 0.431 m),
while the robot's moves are exact. The solver cannot make both agree, so the pixel error grows, and the depth camera,
which measures distance on its own, disagrees with the board's distance. `square_scan.py` repeats the solve for many
sizes; the true size gives the smallest error.

**Why the arm can hide the board.** The camera looks down from above the table, and the board sits on the flange,
below the wrist. When the planner tilts the board towards the robot, the forearm (between joints A5 and A6) can come
between the camera and part of the board. The line-of-sight check draws a straight line from the camera to every
corner and to the outline of the board, and tests it against the arm's links, each modelled as a cylinder with
rounded ends, 6–8 cm in radius. On 2026-12-03 the pose that failed in both collections had the line of sight 2.5 cm
inside the forearm; poses that the operator saw partly covered were 0.8–1.3 cm inside; the planner now refuses
anything more than 0.5 cm inside.

The verification in step 8 does the same check on poses that were never used in the solve, which is the honest test.

## 11. Rehearsal without the robot

You can run the whole procedure on lbr-stack's mock hardware with a rendered camera that sees the board on the
simulated flange:

```bash
MOCK_BOARD=config/board_chessboard_5x7_21mm.json MOCK_MOUNT=arm MODE=AUT bash tests/mock_e2e.sh
```

It collects, solves, compares the result with the known truth, and verifies. Results go to `results/tests/`. On the
lab laptop there is also a one-click guided version of steps 1–10, `bash handeye_oneclick.sh`; its prompts are in
Chinese.

## 12. Appendix: the lab cell's calibration of 2026-12-03

This is the result of the run in section 7. It is valid only while the camera stays exactly where it was fixed on
2026-12-03 (D456 on its stand above the table). If the camera has been moved or touched since, calibrate again.

| | |
| --- | --- |
| Solved | 2026-12-03 14:23:09, verdict GOOD |
| Frames | `lbr_link_0` (robot base) ← `camera_color_optical_frame` (colour camera, x right, y down, z forward) |
| Board | 5 × 7 chessboard, 21.45 mm squares |
| Quality | 17 of 18 samples; pixel RMS 0.29 px; leave-one-out board centre median 0.46 mm, max 1.20 mm; camera 1-sigma 0.14 / 0.17 / 0.12 mm |
| Verification | 5 new poses and the start pose: board centre median 0.50 mm, max 1.82 mm |
| Depth | the D456 depth reads +4.4 mm against the board (0.39–0.50 m) |

**`T_base_camera`**: the camera in the robot base, `p_base = T_base_camera · p_camera`:

```python
import numpy as np
T_base_camera = np.array([
    [+0.001912, -0.963855, +0.266421, +0.052553],
    [-0.999943, +0.000967, +0.010675, +0.515555],
    [-0.010547, -0.266426, -0.963798, +0.689491],
    [+0.000000, +0.000000, +0.000000, +1.000000],
])
```

- camera position in `lbr_link_0`: x +0.0526, y +0.5156, z +0.6895 m (0.863 m from the base
  origin); the optical axis points down, 15.5° from vertical
- quaternion (x, y, z, w): -0.700846, +0.700509, -0.091273, +0.098845
- roll, pitch, yaw (deg, about the fixed x, y, z axes): -164.55, +0.60, -89.89

**`T_camera_base`**, the inverse, for drawing points of the robot into the image (`p_camera = T_camera_base · p_base`):

```python
T_camera_base = np.array([
    [+0.001912, -0.999943, -0.010547, +0.522697],
    [-0.963855, +0.000967, -0.266426, +0.233854],
    [+0.266421, +0.010675, -0.963798, +0.645025],
    [+0.000000, +0.000000, +0.000000, +1.000000],
])
```

**For ROS TF**: the same camera pose for `realsense2_camera`'s `camera_link` frame (x forward, y left, z up),
`T_base_camera_link`, published as a static transform (the camera node adds `camera_link → camera_color_optical_frame`
itself):

```bash
ros2 run tf2_ros static_transform_publisher --x 0.052516 --y 0.574671 --z 0.689643 \
  --qx 0.00244147 --qy 0.60708149 --qz 0.00258334 --qw 0.79463163 \
  --frame-id lbr_link_0 --child-frame-id camera_link
```

**Colour intrinsics** used in this calibration (the camera's factory values, 1280 × 720), for `pixel_to_base()` in
section 8:

```python
K = np.array([[646.1531, 0.0, 646.2775],
              [0.0, 645.3404, 378.8295],
              [0.0, 0.0, 1.0]])
D = np.array([-0.054496, 0.062600, -0.000462, 0.000229, -0.019608])   # k1, k2, p1, p2, k3
```
