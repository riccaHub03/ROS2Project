# MedRob iiwa control kit

Move the lab's KUKA LBR iiwa 7 from your own computer, with the same programs that run on the lab laptop.

**All commands on one page:** [CHEATSHEET.md](CHEATSHEET.md) (printable: [CHEATSHEET.pdf](CHEATSHEET.pdf)).

| Program | What it does | Start |
| --- | --- | --- |
| Mirror window | A PyBullet twin of the iiwa 7 runs on your computer and the real robot follows it. The window has joint, Cartesian and program tabs. It is also the way into your own pipeline (section 6) | `bash scripts/open_mirror_windows.sh` |
| `twin_program` | Runs a motion program (straight lines, a square, a joint wave) through the twin | `ros2 run medrob_lab_demos twin_program programs/line_x_30mm.json` |
| Cartesian window | Larger-range Cartesian jogging with lbr-stack's twist controller and a safety supervisor | `ros2 run medrob_lab_demos cartesian_jog` |
| `examples/move_demo.py` | The smallest program that moves the robot: it streams joint positions at 100 Hz. Start here for your own controller | `python3 examples/move_demo.py` |

All four talk to the robot through lbr-stack's FRI driver. The kit installs lbr-stack at exactly the versions of the lab
laptop: FRI 1.16, the version of the lab controller.

What has been tested:

- On the lab laptop (Ubuntu 22.04, ROS 2 Humble): the mirror moved the real robot in AUT (24 Nov 2026).
- The mirror, the programs, the Cartesian window and `move_demo.py` on lbr-stack mock hardware.
- The Cartesian window and `move_demo.py` have not yet moved the real robot.

## 1. Requirements

- **Ubuntu 22.04 with ROS 2 Humble** (`ros-humble-desktop`), the same as the Docker image of your ROS2Project. Other
  ROS versions are not supported: lbr-stack's Jazzy releases changed the controller files these tools use.
- A wired Ethernet port or a USB-Ethernet adapter.
- Internet for the first installation (it downloads lbr-stack from GitHub), and about 2 GB of disk.
- Docker is possible but not tested: the container needs the host network (`--network host`; FRI is UDP on port
  30200) and a display for the windows.

## 2. Install (once)

```bash
git clone https://github.com/jackysqing-max/medrob-iiwa-kit.git ~/medrob_iiwa_kit
cd ~/medrob_iiwa_kit && bash scripts/install.sh
```

Keep the folder name `~/medrob_iiwa_kit`: the commands in these documents use it. From a zip copy instead of git:
`cd ~ && unzip medrob_iiwa_kit_*.zip`, then the second line.

It takes 10-20 minutes and does four things:

1. downloads and builds lbr-stack for FRI 1.16 into `lbr_stack/`;
2. builds the PyBullet twin (`lbr_pybullet_ros/`);
3. builds this kit's ROS 2 package (`ros2_ws/`);
4. writes the robot model files with the paths of your computer.

If it stops with `Missing system packages` or `rosdep reports missing dependencies`, run the commands it prints, then
run it again. On a small laptop use `JOBS=2 bash scripts/install.sh`.

In **every terminal** afterwards:

```bash
source ~/medrob_iiwa_kit/scripts/env.sh
```

Without it, the programs cannot see each other.

To get a newer version later (re-running the installer is safe; lbr-stack is not downloaded again):

```bash
cd ~/medrob_iiwa_kit && git pull && bash scripts/install.sh
```

### Check the installation without the robot

```bash
bash scripts/test_all_mock.sh      # every offline test, about 10 minutes; ends with "all tests exited with 0"
```

It runs, each in its own ROS domains:

| Test | What it checks |
| --- | --- |
| `scripts/test_twin_program_mock.sh` | twin + mirror + lbr-stack mock hardware: align, arm, the programs are checked and run |
| `scripts/test_control_panel_mock.sh` | the mirror window's tabs, clicked by a script |
| `examples/test_move_demo_mock.sh` | `move_demo.py` moves the mock robot (A1, A6, A7) and back |
| `scripts/test_cartesian_jog_mock.py`, `test_cartesian_handover_mock.py`, `cartesian_jog_gui_smoke.py` | the Cartesian window's supervisor, the switch back to joint control (no jump), the window itself |

To try the Cartesian window by hand on mock hardware: terminal 1 `bash scripts/twist_mock.sh 79`, terminal 2
`ros2 run medrob_lab_demos cartesian_jog --domain 79`.

## 3. Network to the robot (once per computer)

1. Connect an Ethernet cable from your computer to the X66 port of the KUKA controller.
2. Run:

   ```bash
   bash ~/medrob_iiwa_kit/scripts/setup_network.sh
   ```

   It finds your Ethernet port, gives it the address **192.168.10.11/24** (the lab's LBRServer only sends to this
   address; no gateway, so your internet stays on Wi-Fi), checks that the controller (192.168.10.10) answers, and
   warns when another connection is also on 192.168.10.x. With several Ethernet ports it lists them: run it again
   with the port's name. Ubuntu may ask for your password.
3. If it says that the firewall is on, run the `sudo ufw allow ...` line it prints, once. Without it the driver waits
   forever with `Awaiting robot heartbeat`.

The same by hand: `nmcli con add type ethernet ifname <port> con-name kuka-fri ipv4.method manual ipv4.addresses
192.168.10.11/24`, `nmcli con up kuka-fri`, `ping -c 3 192.168.10.10`, and if ufw is on
`sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp`.

Only one computer at a time can be on the robot network with this address, and only one driver can run at a time
(both use UDP port 30200).

## 4. Start the robot

**Driver first, then LBRServer.** With the cable plugged in and section 3 done, the quickest way is
`bash ~/medrob_iiwa_kit/scripts/open_mirror_windows.sh` (it starts the driver), then step 2 below.

1. Driver. The mirror script starts it for you; for the other programs:

   ```bash
   source ~/medrob_iiwa_kit/scripts/env.sh
   export ROS_DOMAIN_ID=30
   ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7
   ```

   It prints `Awaiting robot heartbeat` once per second until LBRServer runs.

2. smartPAD: Applications, `LBRServer`. In the dialogs choose `10` (ms), `192.168.10.11`, `POSITION_CONTROL`,
   `POSITION`.
   - **T1**: hold the enabling switch and Start for the whole session.
   - **AUT**: press Start once.
3. Check, in another terminal (same `ROS_DOMAIN_ID`): `ros2 topic echo --once /lbr/state` must show
   `session_state: 4` (COMMANDING_ACTIVE). `operation_mode` is 0 in T1 and 2 in AUT.

**ROS domains.** Every program must run in the driver's ROS domain.

- The mirror script runs the driver in domain 30 and the twin in domain 87.
- The Cartesian window connects to domain 30 (`--domain N` for another one).
- `move_demo.py` uses the domain of its terminal (`export ROS_DOMAIN_ID=30`).

## 5. The programs

- **Mirror window** and its tabs: [docs/mirror.md](docs/mirror.md).
- **Programs** for the Program tab or `twin_program`: [programs/README.md](programs/README.md).
- **Cartesian window**: [docs/cartesian_jog.md](docs/cartesian_jog.md). Run it only while the mirror is disarmed;
  press "Back to joint position" before you use the mirror again.
- **Your own program**: read [examples/move_demo.py](examples/move_demo.py) first (about 270 lines). Try it with
  `--dry-run`, then on mock hardware (`bash examples/test_move_demo_mock.sh`), then on the robot in T1.

The driver's topics (namespace `/lbr`):

| Topic | Type | Use |
| --- | --- | --- |
| `/lbr/joint_states` | `sensor_msgs/JointState` | measured joint angles, about 100 Hz |
| `/lbr/state` | `lbr_fri_idl/LBRState` | `session_state` (4 = COMMANDING_ACTIVE), `operation_mode` (0 T1, 1 T2, 2 AUT) |
| `/lbr/command/joint_position` | `lbr_fri_idl/LBRJointPositionCommand` | 7 joint angles in rad; send every 10 ms while moving |
| `/lbr/command/twist` | `geometry_msgs/Twist` | TCP velocity, only while `twist_controller` is active (the Cartesian window switches it) |

Rules that `move_demo.py` follows, and your own program should follow too:

- **Start from the measured position.** The joint-position controller keeps the last command it received, also from
  an earlier program. Your first command must be the current measured pose, or the robot jumps back to the old one.
- **Small steps.** At most 0.2 rad/s per joint, with smooth starts and stops.
- **Stop sending when anything is wrong.** Joint states stop, `session_state` leaves 4, the operating mode changes,
  or commanded and measured angles differ by more than about 0.08 rad. When nothing is sent, the robot holds still.

## 6. Your pipeline: twin, then the real robot

Your executor publishes `nav_msgs/Path` on `/lbr_tutorial/cartesian_path` and reads `/lbr_tutorial/status`. The
twin listens on the same topics.

1. Open the mirror windows (`bash scripts/open_mirror_windows.sh`) and start LBRServer.
2. Run your executor in the twin's ROS domain, `ROS_DOMAIN_ID=87`, with `frame_id` `lbr_link_0`: the twin executes
   your path.
3. Align and arm the mirror: the real robot follows the twin.

Limits of the mirror:

- every joint stays within ±20° of the pose where the mirror was armed: a path that needs more is stopped at that box;
- joint speeds are limited (0.25 rad/s), and wrist and flange speeds as well (0.2 m/s).

Try every new path on the twin alone first, with the mirror disarmed.

## 7. Safety, always

- **T1**: the robot moves only while the enabling switch and Start are held. Release to stop.
- **AUT**: there is no enabling switch. Nobody within reach of the arm, and the emergency stop within your reach.
  `move_demo.py` needs `--aut`, a typed `y` and a 3 s countdown. The Cartesian window asks for confirmation.
- **Stop now**: release the enabling switch (T1), the STOP key or the emergency stop on the smartPAD, `H` or `Space`
  in the mirror window, `q` or Ctrl-C in a program.
- Run every new program slowly in T1 first.
- Never run two drivers at the same time.

## 8. When something goes wrong (from the lab sessions)

| Symptom | Cause | Fix |
| --- | --- | --- |
| The driver prints `Awaiting robot heartbeat` forever | the firewall drops FRI, wrong address, or LBRServer not running | section 3; LBRServer's IP must be `192.168.10.11`; `ping 192.168.10.10` |
| After the smartPAD was restarted, or LBRServer stopped, the driver printed `LBR left COMMANDING_ACTIVE`, yet the robot still looks connected | the driver does not exit: it keeps publishing the last joint state and no longer talks to the robot | Ctrl-C the driver, start it again, then start LBRServer again |
| smartPAD: `Timeout before FRI connection quality reached GOOD or EXCELLENT` | LBRServer was started against a driver in that stale state | as above: driver first, then LBRServer |
| `UDP port 30200 is already in use` | another driver is running | stop it (Ctrl-C in its terminal) |
| In T1 the connection drops after a few seconds | the enabling switch or Start was released (T1 is hold-to-run) | hold both for the whole session |
| A program moves nothing and stops with a tracking error | the active controller is not the joint-position one (e.g. after the Cartesian window) | in the Cartesian window press "Back to joint position" |
| The mirror refuses to arm | a joint is within 5° of its limit | jog away in T1 |
| Two programs fight over the robot | the mirror is armed while another program sends commands | disarm the mirror (`Space`) first |
| `/lbr/state` shows a time in 2017 | the controller's clock is not set | harmless: these tools use the computer's clock |

## 9. What is inside

| Folder | Content |
| --- | --- |
| `scripts/` | `install.sh`, `env.sh`, `setup_network.sh`, `open_mirror_windows.sh`, mock tests, `twist_mock.sh`, `mirror_demo_auto.py` (scripted align, arm, small A1 move, disarm) |
| `ros2_ws/src/medrob_lab_demos/` | ROS 2 package: `sim_to_real_mirror`, `mirror_view` (window with tabs), `twin_program`, `cartesian_jog`; the mirror's safety limits in `config/mirror_safe.yaml` |
| `lbr_pybullet_ros/` | the PyBullet twin (packages `lbr_pybullet_tutorial`, `lbr_pybullet_control`) |
| `twin/`, `config/` | robot model files (`*.in` templates; `install.sh` writes the final files), DDS profile |
| `programs/` | motion programs (JSON) |
| `examples/` | `move_demo.py` and its mock test |
| `docs/` | `mirror.md`, `cartesian_jog.md` |
| `lbr_stack/` | created by `install.sh`: lbr-stack sources and build |

lbr-stack versions used: `lbr-stack/fri` at 1995140 (branch fri-1.16), `lbr-stack/lbr_fri_idl` at e422bff (branch
fri-1), `lbr-stack/lbr_fri_ros2_stack` at tag `humble-v2.2.3`. Licences: lbr-stack and `lbr_pybullet_ros` are
Apache-2.0; the FRI client library comes from the `lbr-stack/fri` repository under its own terms.
