# iiwa 7 control kit: cheat sheet

https://github.com/jackysqing-max/medrob-iiwa-kit · Ubuntu 22.04 + ROS 2 Humble · details in [README.md](README.md), [docs/mirror.md](docs/mirror.md), [docs/cartesian_jog.md](docs/cartesian_jog.md). Printable one-page version: [CHEATSHEET.pdf](CHEATSHEET.pdf).

## 1. Install (once per computer)

```bash
git clone https://github.com/jackysqing-max/medrob-iiwa-kit.git ~/medrob_iiwa_kit
cd ~/medrob_iiwa_kit && bash scripts/install.sh  # 10-20 min; JOBS=2 on a small laptop
bash scripts/test_all_mock.sh                    # offline check, no robot needed
```

The check must end with `all tests exited with 0`. If the installer stops, run the commands it prints, then run it again. Update later: `cd ~/medrob_iiwa_kit && git pull && bash scripts/install.sh`

## 2. In every new terminal

```bash
source ~/medrob_iiwa_kit/scripts/env.sh  # without it the programs cannot see each other
```

## 3. Network to the robot (first time on a computer)

Ethernet cable from your laptop to port **X66** of the KUKA controller, then:

```bash
bash ~/medrob_iiwa_kit/scripts/setup_network.sh  # add the port name if it lists several
```

It sets `192.168.10.11/24` (internet stays on Wi-Fi) and pings the controller `192.168.10.10`. If it says ufw is on, run once: `sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp`. Next time the connection comes back by itself. **One laptop at a time** on the robot.

## 4. Every session: move the robot with the mirror

1. `bash ~/medrob_iiwa_kit/scripts/open_mirror_windows.sh`: terminals **R** (driver, domain 30), **S** (window + twin), **M** (mirror).
2. smartPAD: Applications, `LBRServer`: `10` ms, `192.168.10.11`, `POSITION_CONTROL`, `POSITION`. **T1**: hold the enabling switch and Start all the time. **AUT**: press Start once; nobody within reach.
3. Click into the window. `A` align (wait for READY TO ARM), `Space` arm (green frame), move with the Joint / Cartesian / Program tabs, `Space` disarm.
4. End: disarm, `q` in terminal M, stop LBRServer, Ctrl-C in terminal R, close the window.

Each joint stays within ±20° of the armed pose; a command that would go past 17° is refused.

## STOP

> **Stop now.** Window: `H` hold · `Space` disarm · `Stop` (Program tab).   Program: `q` or Ctrl-C.   T1: release the enabling switch.   Always: STOP key or emergency stop on the smartPAD.

## 5. Other ways to move the robot (driver running)

**Program from the terminal**: moves the twin; with the mirror armed the robot follows. Files in `programs/`: `line_x_30mm`, `line_y_30mm`, `line_z_30mm`, `square_xy_40mm`, `joint_wave`. Add `--check-only` to check the path without moving.

```bash
ros2 run medrob_lab_demos twin_program ~/medrob_iiwa_kit/programs/line_x_30mm.json
```

**Cartesian window** (mirror disarmed): Switch to Cartesian, jog, then **Back to joint position** before you use the mirror again.

```bash
ros2 run medrob_lab_demos cartesian_jog  # connects to domain 30
```

**Your own joint program**: start from the example (A1 ±15°, A6 ±10°, A7 ±30°, then back; mirror disarmed):

```bash
export ROS_DOMAIN_ID=30
python3 ~/medrob_iiwa_kit/examples/move_demo.py --dry-run  # shows the plan only
python3 ~/medrob_iiwa_kit/examples/move_demo.py            # T1: asks y, then moves
python3 ~/medrob_iiwa_kit/examples/move_demo.py --aut      # AUT: type y, 3 s countdown
```

## 6. Driver by hand (without the mirror script)

```bash
export ROS_DOMAIN_ID=30
ros2 launch lbr_bringup hardware.launch.py \
    ctrl:=lbr_joint_position_command_controller model:=iiwa7  # then start LBRServer
ros2 topic echo --once /lbr/state                             # 2nd terminal, same domain
```

Until LBRServer runs, it prints `Awaiting robot heartbeat`. Connected: `session_state: 4`. `operation_mode`: 0 = T1, 2 = AUT.

## 7. Topics

| Topic | Type | Use |
| --- | --- | --- |
| **Driver, domain 30** |  |  |
| `/lbr/joint_states` | `sensor_msgs/JointState` | measured angles, ~100 Hz |
| `/lbr/state` | `lbr_fri_idl/LBRState` | session_state, operation_mode |
| `/lbr/command/joint_position` | `lbr_fri_idl/LBRJointPositionCommand` | 7 angles (rad), every 10 ms |
| `/lbr/command/twist` | `geometry_msgs/Twist` | only in the Cartesian window's mode |
| **Twin, domain 87** (armed mirror: the robot follows) |  |  |
| `/lbr_tutorial/cartesian_path` | `nav_msgs/Path` | your path, frame_id `lbr_link_0` |
| `/lbr_tutorial/joint_goal` | `sensor_msgs/JointState` | one joint goal |
| `/lbr_tutorial/pose_goal` | `geometry_msgs/PoseStamped` | one TCP goal |
| `/lbr_tutorial/status` | `std_msgs/String` | the twin's status (read it) |
| `/lbr_tutorial/cancel` | `std_srvs/Trigger` (service) | stops the twin's motion |

## 8. Rules for your own code

1. The first command is the **current measured pose**: the controller keeps the last command, also from an earlier program.
2. At most **0.2 rad/s** per joint, smooth start and stop.
3. Stop sending when joint states stop, `session_state` leaves 4, the mode changes, or command and measurement differ by more than 0.08 rad.
4. New code: the twin alone first (mirror disarmed), then the robot slowly in T1, only then AUT.
5. One driver at a time (UDP port 30200).

## 9. Practice without the robot

```bash
bash ~/medrob_iiwa_kit/scripts/test_twin_program_mock.sh  # twin + mirror + mock robot
bash ~/medrob_iiwa_kit/scripts/twist_mock.sh 79           # terminal 1: mock robot
ros2 run medrob_lab_demos cartesian_jog --domain 79       # terminal 2: Cartesian window
```

## 10. When something goes wrong

| You see | Do |
| --- | --- |
| `Awaiting robot heartbeat` forever | LBRServer running with IP `192.168.10.11`? Run `setup_network.sh` again; firewall rule (section 3) |
| `UDP port 30200 is already in use` | another driver runs: Ctrl-C it |
| `LBR left COMMANDING_ACTIVE` (smartPAD restarted or LBRServer stopped) | Ctrl-C the driver, start it again, start LBRServer, then `A`, `Space` |
| smartPAD: `Timeout before FRI connection quality reached GOOD` | the same: driver first, then LBRServer |
| T1: the connection drops after a few seconds | keep holding the enabling switch and Start |
| Arm refused | a joint is within 5° of its limit: jog away in T1 |
| A program moves nothing, tracking error | after the Cartesian window: press Back to joint position |
