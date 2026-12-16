# 用本电脑写程序控制 iiwa 7：运动 demo

`move_demo.py` 是一个约 200 行的 Python 程序，演示怎样在本电脑上写程序让 KUKA LBR iiwa 7 动起来。它从机器人当前的姿态出发，依次做：

1. A1（底座）转 +15°、再转到 −15°；
2. A6（手腕）摆 +10°、再到 −10°；
3. A7（法兰）转 +30°、再到 −30°；
4. 回到出发姿态。

全程约 31 s。每个关节最快 0.2 rad/s，每段起停都平滑。

## 1. 程序和机器人怎么连起来

```
你的程序 ──ROS 2 话题 /lbr/command/joint_position，每 10 ms 一次──▶ lbr-stack 驱动（本电脑）
        ──FRI，网线 UDP，每 10 ms──▶ LBRServer（KUKA 控制柜上的应用）──▶ 电机
反馈：驱动发布 /lbr/joint_states（各关节实测角度）和 /lbr/state（FRI 会话状态、T1/T2/AUT 模式）
```

- 程序本身不直接和机器人通信，只往话题上发关节角，驱动负责转发。
- 程序必须**持续地**发：每 10 ms 发一个新的目标角度，每次只走一小步（0.2 rad/s 时一步 0.002 rad）。
- 程序停发时，驱动保持最后一个指令，机器人停在原处不动。

## 2. 程序的结构（`move_demo.py`）

| 部分 | 做什么 |
| --- | --- |
| 1 运动 | 文件开头的 `WAYPOINTS_DEG`：每一行是相对出发姿态的 7 个关节偏移（度）。要换动作，只改这张表 |
| 2 规划 | `plan()`：每段用时 T = π/2 × 最大关节变化 ÷ 0.2 rad/s，保证峰值速度不超过 0.2 rad/s；`check_limits()` 拒绝离关节限位不到 10° 的路点 |
| 3 节点 | `MoveDemo`：订阅 `/lbr/joint_states`、`/lbr/state`，创建 `/lbr/command/joint_position` 的发布者 |
| 4 发送 | `step()` 每 10 ms 调用一次：按余弦曲线 s = (1 − cos(πt/T))/2 算出此刻的目标角度，检查后发出 |
| 5 主程序 | 等关节状态、打印计划、问 `y`、开始发送、结束后把指令和实测角度写进 CSV |

**每次发送前的检查**，任何一条不满足就立即停发：
- 关节状态超过 0.25 s 没更新（驱动停了）；
- FRI 会话不是 `COMMANDING_ACTIVE`（使能键或 Start 松开了）；
- 指令和实测角度相差超过 0.08 rad。

## 3. 先在模拟硬件上试（不需要机器人）

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration
demo_motion/test_mock.sh
```

脚本会启动 lbr-stack 的模拟硬件（ROS_DOMAIN_ID 78，不影响别的程序），运行 demo，结束后关掉模拟硬件。正常输出依次是：计划表、7 行 `reached …`、`done: back at the start pose`，以及 CSV 路径（在 `demo_motion/results/tests/`）。模拟硬件没有 `/lbr/state`，所以会提示 FRI 会话没有检查，这是正常的。

## 4. 在真机上运行（T1）

### 4.1 一次性准备

笔记本通过扩展坞的网口连到控制柜的 X66 口，然后执行：

```bash
sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp   # 放行 FRI，只需一次
nmcli con up kuka-fri                                              # 笔记本有线 IP 192.168.10.11/24
ping -c 3 192.168.10.10                                            # 控制柜 X66，必须能通
```

### 4.2 每次运行

每个新终端先执行：

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration
source env.sh
```

1. **摆好出发姿态**：smartPAD 在 T1 下点动机器人，让手臂周围 40 cm 内没有东西，各关节离限位都有余量。A1 会左右各转 15°，注意手臂扫过的范围。
2. **终端 R，启动驱动**（一定要在 LBRServer 之前）：

   ```bash
   ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7
   ```

   每秒出现一行 `Awaiting robot heartbeat ...`。
3. **smartPAD，启动 LBRServer**：在 Applications 里选 `LBRServer`，对话框依次选 `10`（ms）→ `192.168.10.11` → `POSITION_CONTROL` → `POSITION`。按住使能键（中间档），同时按住 Start。终端 R 出现 `COMMANDING_ACTIVE` 就是连上了。
4. **终端 D，先只看计划**：

   ```bash
   python3 demo_motion/move_demo.py --dry-run
   ```

   打印 FRI 会话（应为 `COMMANDING_ACTIVE`、`T1`）、出发姿态、7 段运动和每段用时。
5. **运行**（使能键和 Start 一直按住）：

   ```bash
   python3 demo_motion/move_demo.py
   ```

   输入 `y` 后开始运动（只有一个人时：先运行 `python3 demo_motion/move_demo.py --yes`，再去 smartPAD 按住使能键和 Start，程序等到 `COMMANDING_ACTIVE` 就自动开始）。终端每到一个路点打印一行 `reached …`，最后打印 `done: back at the start pose` 和 CSV 路径，这时才能松手。第一次建议加 `--scale 0.5`，每个动作减半。

### 4.3 停止，或再来一次

- **随时可以停**：松开使能键，机器人立即停；程序打印 `STOPPED: …` 并说明原因。
- **松手后驱动会退出**（打印 `LBR left COMMANDING_ACTIVE. Please re-run lbr_bringup`）。再来一次时：
  1. 终端 R 里 Ctrl-C，再按 ↑ 回车，重启驱动；
  2. smartPAD 上重新启动 LBRServer，按住使能键和 Start；
  3. 重新运行 `move_demo.py`。它总是从机器人当前所在的姿态出发。

## 5. 参数

| 参数 | 作用 | 默认 |
| --- | --- | --- |
| `--scale` | 所有偏移乘这个系数，范围 0–1 | 1.0 |
| `--vmax` | 每个关节的最大速度，rad/s，最多 0.3 | 0.2 |
| `--pause` | 每个路点停留时间，s | 0.5 |
| `--dry-run` | 只打印计划，不动 | — |
| `--yes` | 不问 `y`：等到机器人进入 `COMMANDING_ACTIVE` 就开始（一个人、双手都在 smartPAD 上时用） | — |
| `--wait` | 等 `COMMANDING_ACTIVE` 的最长时间，s | 120 |
| `--aut` | 允许在 AUT 下运动（没有使能键保护）：每次都要输入 `y`，再倒计时 3 s；不加时程序在 AUT 下拒绝运动 | — |

## 6. 写自己的运动

1. 复制 `move_demo.py`，改开头的 `WAYPOINTS_DEG`。例如让 A2 和 A4 一起动：`("bend", [0, 10, 0, -10, 0, 0, 0])`。
2. 先 `--dry-run` 看计划，再用 `demo_motion/test_mock.sh` 在模拟硬件上跑通，最后上真机。
3. 发送部分（`step()` 和它的三条检查）保持不变。

## 7. 测过什么（2026-11-24，模拟硬件）

- 全程 30.9 s，发送 3091 个指令（100 Hz），7 个路点都到达，最后回到出发姿态。
- 运动中途杀掉模拟驱动：程序在 0.25 s 内停发并打印 `STOPPED: joint states stopped …`，退出码 1。
- 还没有在真机上运行过。

## 8. 文件

| 文件 | 内容 |
| --- | --- |
| [move_demo.py](move_demo.py) | demo 程序 |
| [test_mock.sh](test_mock.sh) | 在模拟硬件上跑 demo |
| `results/` | 每次运行的 CSV：时间、所在段、7 个指令角、7 个实测角（弧度） |
