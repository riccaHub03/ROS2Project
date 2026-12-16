# 真机操作单：接相机、相机检查、手眼标定

按顺序做，每一步写了要看到什么才往下走。约 45 min。

**当前状态（2026-11-24）**：
- 相机检查和内参检查在 11-23 已经用这台 D456 做完，保留出厂内参；
- 手眼标定的采集、求解和验证程序，以及运动 demo，都只在 lbr-stack 模拟硬件上测过，**还没在真机上跑过**。

**模式和人员**：
- **T1**：建议两个人，A 拿 smartPAD（按住使能键和 Start），B 操作笔记本。只有一个人时，在运动命令后加 `--yes`：程序会一直等到机器人进入 `COMMANDING_ACTIVE` 再自动开始，所以先在笔记本上运行命令，再双手去按 smartPAD。
- **AUT**（一个人）：smartPAD 上启动 LBRServer 时**按一次 Start**，不用一直按住。运动命令都要加 `--aut`，否则程序拒绝运动。每次运动前程序都要求输入 `y`，`--yes` 在 AUT 下不起作用，然后倒计时 3 s。运行中如果模式变了（比如切回 T1），立即停。
  - 怎么停：笔记本上按 `q` 或 Ctrl-C，或者按 smartPAD 的 STOP 键、急停。
  - 开始前确认：机械臂可达范围内没有人，急停在手边。

**随时可以停**：松开使能键，机器人立即停。

---

## 0. 开始前（做过就跳过）

- [ ] **标定板**：
  - A4 PDF `board/charuco_A4_4x6_45mm.pdf` 按"实际大小 / 100%"打印；
  - 用尺量：刻度条 100 mm，横向 4 格 180 mm；
  - 贴平在 3–5 mm 的亚克力板或铝板上；
  - 用 3D 打印的小支架、螺丝或卡箍**牢固**地固定在法兰上，印刷面朝外。
- [ ] **相机**：
  - 装在机器人对面，桌面上方约 0.9 m，向下 55–60° 看工作区，离最近的器械至少 0.6 m；
  - 三脚架锁紧。标定后不能再动。
- [ ] **网络**（只做一次）：笔记本通过扩展坞网口连控制柜 X66 口，然后执行：

  ```bash
  sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp
  nmcli con up kuka-fri          # 笔记本有线 IP 192.168.10.11/24
  ping -c 3 192.168.10.10        # 必须能通
  ```

## 1. 打开三个终端（或用 `scripts/open_windows.sh camera` 一次打开相机和检查窗口）

每个终端都先执行：

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration
source env.sh
```

- **终端 C**：相机
- **终端 R**：机器人驱动
- **终端 D**：运行程序

## 2. 接相机并检查（约 5 min，不需要机器人）

1. 相机 USB-C 线直接插笔记本的 USB 3 口，不经过扩展坞。
2. **终端 C**：

   ```bash
   scripts/camera.sh
   ```

   ✔ 打印 `Intel RealSense D456`、固件 5.17.x、USB 3.2，然后开始发布图像。**之后一直开着。**
3. 镜头先对着桌面或墙，0.6–1.2 m。**终端 D**：

   ```bash
   python3 scripts/camera_check.py
   ```

   ✔ 最后一行 `camera check: OK`，平面 RMS 和 expected 同一量级（1.2 m 处约 3 mm）。
4. **器械参照（可选）**：把手术器械平放在桌上，运行 `python3 scripts/instrument_probe.py`。在画面里点器械两端，窗口显示两点间的距离，可以和尺子比，用来检查内参和深度；手眼标定完成后还会显示每个点在机器人底座坐标系里的坐标。器械是抛光金属，深度会取它旁边的桌面，所以比器械表面低几毫米。按 `q` 退出。机器人不会动。
5. 内参：11-23 已完成，不用再做。只有相机换过、摔过或者升级了固件时，才运行 `python3 scripts/intrinsics_check.py`。

## 3. 接机器人，先跑运动 demo（约 10 min，T1）

第一次用 FRI 控制机器人，先用小动作确认整条链路正常。

1. **smartPAD**：T1 模式。点动机器人到手臂周围 40 cm 内没有东西的姿态。A1 会左右各转 7.5°。
2. **终端 R**：

   ```bash
   ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7
   ```

   ✔ 每秒一行 `Awaiting robot heartbeat ...`。**驱动一定要在 LBRServer 之前启动。**
3. **smartPAD**：Applications → `LBRServer`。对话框依次选：
   - `10`（ms）
   - `192.168.10.11`
   - `POSITION_CONTROL`
   - `POSITION`

   然后按住使能键（中间档），同时按住 Start。AUT：按一次 Start 即可。

   ✔ 终端 R 出现 `COMMANDING_ACTIVE`。
4. **终端 D**：

   ```bash
   python3 demo_motion/move_demo.py --scale 0.5          # T1 一个人时加 --yes；AUT 加 --aut
   ```

   ✔ 打印 `FRI session COMMANDING_ACTIVE, mode T1`、计划表；输入 `y` 后机器人慢慢动，最后打印 `done: back at the start pose`。
5. 松手。驱动会打印 `LBR left COMMANDING_ACTIVE` 并退出，这是正常的。

## 4. 找手眼标定的起始姿态（约 5 min，不需要 FRI）

**终端 D**：

```bash
python3 scripts/board_view.py
```

在 T1 下点动机器人，直到窗口边框变绿、显示 `GOOD START POSE`，然后按 `q`。条件：

- 整块板都在画面里，离画面边缘有距离；
- 板离相机 0.6–1.1 m，大致正对相机（夹角小于 30°）；
- 板在桌面和桌上物品上方 25–40 cm；
- 板和手臂周围 30 cm 内没有东西。

## 5. 采集（约 3 min；T1 按住约 1.5 min，AUT 加 --aut）

1. **终端 R**：Ctrl-C 后按 ↑、回车，重启驱动（✔ `Awaiting robot heartbeat ...`）。
2. **smartPAD**：再启动 `LBRServer`，选项同第 3 步，按住使能键和 Start，AUT 下按一次 Start（✔ 终端 R 出现 `COMMANDING_ACTIVE`）。
3. **终端 D**：

   ```bash
   python3 scripts/handeye_collect.py          # T1 一个人时加 --yes；AUT 加 --aut
   ```

   如果板中心离法兰面超过 10 cm，还要加 `--pivot 0 0 <距离，单位 m>`。

   ✔ 先检查起始姿态下的标定板，再列出计划：位姿数、每段用时、总时长约 90 s、法兰最低点。
4. 输入 `y`，机器人自己走约 16 个位姿。每个位姿打印一行：角点数、距离、残差。
5. ✔ 回到起始姿态后打印 `samples in results/handeye_<时间>`，这时才能松手。

**中途停了**：
1. 重启驱动；
2. 重新启动 LBRServer（T1 按住，AUT 按一次 Start）；
3. 运行 `python3 scripts/handeye_collect.py --resume results/handeye_<时间>`，已采的位姿会跳过。

## 6. 求解（1 min，不需要机器人）

**终端 D**：

```bash
python3 scripts/handeye_solve.py results/handeye_<时间>
```

✔ `verdict: GOOD`，要求：

| 项 | 要求 |
| --- | --- |
| `samples used` | ≥ 10 |
| `pixel RMS` | ≤ 0.6 px |
| `leave-one-out` | 中位数 ≤ 2.5 mm，最大 ≤ 6 mm |
| `camera 1-sigma` | 每轴 ≤ 1.5 mm |
| `flange orientations span` | ≥ 25° |
| `camera … in lbr_link_0` | 和卷尺量的大致相符 |

GOOD 之后设为当前标定：

```bash
python3 scripts/handeye_solve.py results/handeye_<时间> --install
```

✔ 写入 `config/handeye_current.json`，旧文件备份在 `config/history/`。

## 7. 验证（约 3 min；T1 按住约 40 s，AUT 加 --aut）

标定板不要动。

1. 重启驱动；
2. 启动 LBRServer（T1 按住，AUT 按一次 Start）；
3. **终端 D**：

   ```bash
   python3 scripts/handeye_verify.py --move    # T1 一个人时加 --yes；AUT 加 --aut
   ```

✔ 机器人去 6 个没用于标定的新位姿，再回到原处。板中心误差中位数 ≤ 3 mm、最大 ≤ 6 mm 时，打印 GOOD。

## 8. 发布结果，收尾

1. 把相机接进机器人的 TF 树（发布 `lbr_link_0 → camera_link`）：

   ```bash
   bash results/handeye_<时间>/solve_<时间>/static_tf.sh
   ```

2. 结束：松开使能键；终端 R 和 C 里 Ctrl-C。
3. 把以下内容发给我：
   - `results/handeye_<时间>/solve_<时间>/summary.txt`；
   - 第 7 步终端的最后几行。

**之后**：相机被碰过或挪过，就重做第 4–7 步。标定板拆装过、换了分辨率或深度预设，都不用重做。

---

## 出问题时

| 现象 | 处理 |
| --- | --- |
| `camera.sh` 打印 `No device detected` | 重插 USB 3 口；关掉 realsense-viewer 等占用相机的程序 |
| `camera_check` 报彩色低于 12 Hz | 换 USB 3 口或线；确认每个终端都 source 了 `env.sh` |
| 终端 R 一直 `Awaiting robot heartbeat` | 检查 ping 能否通；LBRServer 的 IP 选 `192.168.10.11`；ufw 规则是否已加 |
| `robot not ready` / `not COMMANDING_ACTIVE` | 驱动先于 LBRServer 启动；T1 下使能键和 Start 都按住（AUT 下按过 Start）；驱动终端 source 了 `env.sh` |
| `the robot is in AUT: it would move without the enabling switch` | 机器人在 AUT：命令加 `--aut`，或者把 smartPAD 切回 T1 |
| 示教器重启过、或 LBRServer 停过以后，机器人连不上或一动就停 | 驱动打印过 `LBR left COMMANDING_ACTIVE` 之后不会自己退出，也不再连接机器人，但还在发旧的关节状态。处理：终端 R 里 Ctrl-C，按 ↑、回车重启驱动，再启动 LBRServer |
| `STOPPED: operating mode changed` | 运行中切换了 T1/AUT：确认模式后用 `--resume` 接着采 |
| `board not usable at the start pose` | 回到第 4 步重新找起始姿态 |
| `STOPPED: tracking error …` | 机器人没跟上（碰到东西或被限速）：检查周围，从起始姿态重来或 `--resume` |
| 很多位姿 `skipped (board not detected)` | 起始姿态太远或太斜，回到第 4 步 |
| 求解报 `flange orientations span` 太小 | 起始姿态靠近关节限位，换一个 A6 离限位更远的姿态 |
| 求解 GOOD、验证误差大 | 采集到验证之间板滑了或相机动了：加固后重做第 4–7 步 |
