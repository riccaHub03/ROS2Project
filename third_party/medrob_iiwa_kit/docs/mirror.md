# Moving the real iiwa 7 from your computer: the sim-to-real mirror

The real KUKA LBR iiwa 7 follows a PyBullet twin that runs on your computer.

- You move the twin, either with the buttons of the mirror window or by loading a program, and the robot follows.
- The robot never receives a command that the twin has not executed first.

```
mirror window ──goals──▶ PyBullet twin (ROS domain 87) ──joint states──▶ sim_to_real_mirror ──▶ lbr-stack driver
                                                                      (filter, limits, box)   (ROS domain 30)
                                                                                                   │ FRI, UDP, 10 ms
                                                                                                   ▼
                                                                                    LBRServer on the KUKA controller
```

## 1. Before you start

- [ ] Your computer's Ethernet is connected to the controller's X66 port and `ping -c 2 192.168.10.10` works.
- [ ] Nobody is within reach of the arm. The emergency stop is within your reach.
- [ ] Every joint is more than 5° from its limit, otherwise the mirror refuses to arm. If not, jog away in T1 first.

## 2. Open the three terminals

```bash
bash ~/medrob_iiwa_kit/scripts/open_mirror_windows.sh
```

This opens three terminals in this order, each with `env.sh` sourced:

| Terminal | Runs | You should see |
| --- | --- | --- |
| R | lbr-stack driver, ROS domain 30 | `Awaiting robot heartbeat ...` once per second |
| S | mirror window, which also starts the headless PyBullet twin in domain 87 | the window opens; `Twin · joint states live` turns green |
| M | `sim_to_real_mirror` between domain 87 and domain 30 | `sim ok`, `not armed yet` |

Logs are saved in `logs/live_<date>/`.

**The driver must be running before LBRServer is started.**

## 3. smartPAD: start LBRServer

1. In Applications, select `LBRServer`.
2. Answer the dialogs: `10` (ms) → `192.168.10.11` → `POSITION_CONTROL` → `POSITION`.
3. Start the application:
   - **T1**: hold the enabling switch (middle position) and Start for the whole session;
   - **AUT**: press Start once.

In the window, `Robot · joint states live` and `FRI · COMMANDING_ACTIVE` turn green.

## 4. In the window

Click once into the window so that it receives the keys.

| Step | Do | See |
| --- | --- | --- |
| 1 | `A` (align) | the blue twin moves to the real robot's pose; the robot does not move. After about 15 s: gap 0.0°, READY TO ARM |
| 2 | `Space` (arm) | ARMED · FOLLOWING, green frame. The robot now follows the twin |
| 3 | move the twin (below) | the robot follows about 0.3–0.6 s later |
| 4 | `Space` (disarm) | the robot holds its last command |

### The tabs on the right

- **Joint**: `−` / `+` for A1–A7, step 1°, 2°, 5° or 10°, plus "Back to the armed pose". Each press is one joint goal of
  about 4 s.
- **Cartesian**: `±X`, `±Y`, `±Z` of the tool centre point in the robot base frame `lbr_link_0`, step 5, 10, 20 or
  50 mm. The TCP moves on a straight line at 0.04 m/s and keeps its orientation. The tab shows the TCP position of the
  twin and of the robot.
- **Program**: `Load program …` (see `programs/`), then `Check`, `Run` and `Stop`.
  - For line programs you can change the amplitude and the number of cycles.
  - `Run` sends one twin goal per corner and waits until the robot has caught up (gap below 0.5°) before the next one,
    so the robot reaches every corner.
- **Info**: per joint, the twin and robot angles, the difference, the change since arming and the distance to the
  limit; the FRI session and the operating mode (T1 / AUT); message rates; the mirror's counters; all nodes in both
  ROS domains.

### Why a command can be refused

Before anything is sent, the command is planned with the twin's own inverse kinematics. If any joint would end up
more than 17° from the armed pose, the command is refused: the box is 20° and 3° are kept as a margin. Inside the box
the robot follows the twin's straight lines; at the box it would be stopped off the line. For a line program, `Check`
also tells you the largest amplitude that fits from the current pose.

The iiwa has 7 joints. When the TCP moves sideways (X or Y), A1 and A3 often turn in opposite directions by more than
the TCP displacement alone would suggest. Start with small amplitudes (20 mm).

## 5. Stop, restart

- **Stop now**: `Stop` (program) · `H` hold · `Space` disarm · emergency stop. In T1, releasing the enabling switch
  also stops the robot.
- **End**: disarm → `q` in terminal M → stop LBRServer on the smartPAD → Ctrl-C in terminal R → close the window. The
  twin closes with the window.
- **After a smartPAD restart, or after LBRServer was stopped**, the driver prints
  `LBR left COMMANDING_ACTIVE. Please re-run lbr_bringup`. It then **keeps running but no longer talks to the robot**,
  and it still publishes the last joint state, so the window may still show the robot as live. If you arm now, the
  mirror disarms itself after a few seconds (tracking error) and the robot does not move. To recover:
  1. Ctrl-C in terminal R, then ↑ and Enter to restart the driver;
  2. start LBRServer again;
  3. `A`, then `Space`.

## 6. Without the window

```bash
ros2 run medrob_lab_demos twin_program ~/medrob_iiwa_kit/programs/line_x_30mm.json --check-only   # plan and check only
ros2 run medrob_lab_demos twin_program ~/medrob_iiwa_kit/programs/line_x_30mm.json --amplitude-mm 20
```

The mirror must be armed for the robot to follow; `twin_program` only moves the twin.

## 7. Troubleshooting

| Symptom | Fix |
| --- | --- |
| Terminal R keeps printing `Awaiting robot heartbeat` | check `ping 192.168.10.10`; the LBRServer IP must be `192.168.10.11` |
| `UDP port 30200 is already in use` | another driver is running (for example the calibration one): stop it first |
| `Robot` line stays grey | the driver publishes nothing before COMMANDING_ACTIVE: start LBRServer (T1: hold) |
| Arm is refused | a joint is within 5° of its limit: disarm and jog away in T1 |
| `Twin · no data` | see the twin's log `~/.ros/log/mirror_view_twin_*.log` |
