# 真实单元手眼标定流程：iiwa 7 + D456 + 5×7 棋盘格，单人、全程 AUT（2026-11-30）

目标：得到 D456 彩色相机在机器人基座 `lbr_link_0` 下的位姿（`config/handeye_current.json`），用它把相机看到的器械位置换算成机器人坐标。

> **2026-12-02 起有一键向导**：`bash handeye_oneclick.sh` 会按这份流程的顺序一步步带着做：第 2 节准备检查 → 第 4、5 节相机 → 第 3 节驱动 → 第 6–11 节，最后自动生成第 12 节的记录表。向导检查每一步的结果；机器人只在采集和验证两步里动，每次都要输入 y。下面是向导背后的完整步骤，手动做时照它。

- **全程 AUT**：一个人，不用使能键；凡是机器人会动的命令都加 `--aut`，每次运动前要输入 `y`，再倒计时 3 s。
- **合格标准**：求解判定 GOOD，并且在 6 个没参与标定的新姿态上，板中心误差中位数 ≤ 3 mm、最大 ≤ 6 mm。
- **总用时约 60 分钟**：准备 15，开机 10，相机检查 5，找起始姿态 10，采集 3，求解 2，验证 5，独立检查 5，收尾 5。
- **参照值**：按真实装法做的 mock 演练（同样的板、同样的脚本、AUT 流程）结果是 GOOD，像素 RMS 0.125 px，工作区点平均误差 0.82 mm，新姿态验证中位数 1.06 mm。真机结果接近这些就算正常。

---

## 1. 现在的实验条件（以最新的实机记录为准）

| 项 | 情况 | 记录来源 |
| --- | --- | --- |
| 机器人 | KUKA LBR iiwa 7 R800；控制柜运行 LBRServer，FRI 1.16；控制柜 192.168.10.10，笔记本 192.168.10.11 | 11-19 现场确认 |
| 网络 | 笔记本没有网口，用扩展坞的网口接控制柜 X66；连接名 `kuka-fri` | 11-19 |
| 操作方式 | 一个人，AUT；LBRServer 按一次 Start 就进入指令模式 | 11-24 第一次 AUT 实机运行（13:57 跑通） |
| 相机 | RealSense D456，**序列号 337122300149，固件 5.17.3.10**。这是 11-24 换上的那台；11-23 做相机检查和内参检查的是**另一台**（337122301514），所以这台**今天要先做自己的相机检查**（第 5 节） | 11-24 相机日志 |
| 相机位置 | 桌面以上约 **0.72 m**，光轴离竖直约 **15°**，几乎从正上方往下看；机器人底座在画面右下角 | 11-24 晚上的录像（最后一批 s01–s12） |
| 标定板 | 黑白棋盘格 **5 × 7 格，4 × 6 = 24 个内角点**，一格 **21 mm**，四个角都是黑格；3D 打印板，平贴在法兰端面上，一颗螺丝穿过舌片固定；**印图案的一面朝向机械臂**；板心离法兰轴约 10 cm，板角最远约 24 cm。法兰上现在没有装夹爪 | 11-24 照片，11-30 重新数过 |
| 配置文件 | `config/board_chessboard_5x7_21mm.json` | |
| ROS 域 | **默认域，任何终端都不要设 `ROS_DOMAIN_ID`**。标定用标定目录自己的驱动，镜像那套（域 30/87）不开：两套驱动都占 UDP 30200，不能同时运行 | 11-24 AUT 启动记录 |
| 程序位置 | `~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration` | |

由此决定的几件事：

1. **板要面朝上，法兰朝下**（姿态类似“悬停在桌面上方”）。相机在上方，印面又朝向机械臂。
2. **板离桌面 25–30 cm，离相机约 0.42–0.55 m。** 采集时板会倾斜最多 20°，A7 转最多 45°，法兰最多比起点低 8 cm。板角伸出约 24 cm，倾斜 20° 时会下沉约 8 cm，所以起点不能更低。这个距离下一格约 25–32 像素，角点很清楚；`camera.sh` 用 848 × 480 深度，最近量程约 0.35 m，深度检查也能用。
3. **板要朝远离机器人底座的方向伸出**（转 A7 来调）。从上往下看，小臂和手腕在法兰上方；板朝外伸时，手臂不会挡住它。棋盘格检测要看到全部 24 个角点，挡住一格就整帧作废。

### 以前在实机上遇到过的问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 驱动一直打印 `Awaiting robot heartbeat`（11-19） | 笔记本防火墙挡住了控制柜发来的 FRI 包 | 第 2 节的 ufw 规则（只需一次）；ping 要通；LBRServer 的 IP 要选 192.168.10.11 |
| 相机日志出现 `Device USB type: 2.1`，随后 `No such device`（11-24 15:45，接在 3-3 口） | 经过扩展坞或 USB 2 口：彩色还有，深度帧会断，甚至掉线 | 直接插笔记本的 USB 3 口（11-23 插 2-2 口时是 USB 3.2） |
| 停过 LBRServer、按过 STOP 键或重启过 smartPAD 后，驱动打印 `LBR left COMMANDING_ACTIVE`，但看起来机器人还“在线”（11-24） | 驱动不退出，继续发最后一帧旧的关节状态，已经不再控制机器人 | 驱动终端 Ctrl-C，重启驱动，再启动 LBRServer |
| smartPAD 报 `Timeout before FRI connection quality reached GOOD or EXCELLENT`（11-19） | 上一条的情况下没重启驱动就启动了 LBRServer | 先重启驱动，再启动 LBRServer |
| `UDP port 30200 is already in use` | 已经有一个驱动在跑（镜像的或标定的） | 只留一个驱动；镜像的三个窗口全部关掉 |
| 用过笛卡尔窗口后，关节指令不起作用、跟踪误差停机 | 激活的是 twist 控制器 | 在笛卡尔窗口点 **Back to joint position**（它会先把当前位姿交给关节位置控制器，再切换，切换时关节只动 0.0x°） |
| 11-24 的停放姿态 A6 = −2.2°，笛卡尔窗口很多方向被拦 | 靠近腕部奇异构型（σ = 0.041） | 先按住 +Rx 约 4 s，A6 到约 −13°，之后各方向都能动 |
| 画面里地上有一块大棋盘格（11-24 录像上方） | 深度出现假平面；还会成为第二块棋盘格，可能被误检 | 标定前挪出画面或盖住 |
| `/lbr/state` 里的时间是 2017 年 | 控制柜时钟没校准 | 没影响：标定程序按笔记本收到数据的时刻配对图像和关节 |
| 板的格数写错（11-24 记成了 5 × 8） | 照片上把板边当成了一排角点 | 用 5 × 7 的配置；看板窗口必须显示 24 个角点 |

---

## 2. 准备（机器人和相机都不用开）

- [ ] **AUT 安全**：实验室的安全配置允许用 AUT，钥匙开关在 AUT；机械臂可达范围内没有人；急停按钮放在手边。
- [ ] **板**：螺丝拧紧。用铅笔在舌片和法兰上画一条贯穿的线，采集后检查线有没有错开。板平放在桌上，看边缘下面有没有缝（翘曲会让像素误差变大）。表面擦干净。
- [ ] **画面里**：把地上的大棋盘格挪出画面，或者盖住。
- [ ] **机器人周围**：把桌上的 smartPAD（录像里放在工作区右上方）、托盘、器械和线缆移开。起始姿态下方和周围 30 cm 内不要有东西。
- [ ] **相机**：三脚架锁紧，从现在起**不要再碰相机**。USB-C 线直接插笔记本的 USB 3 口，不经过扩展坞。
- [ ] **笔记本**：插电源；扩展坞连好，用于网线。
- [ ] **镜像**：镜像的三个窗口（R、S、M）都不要开；开着就全部关掉。
- [ ] **防火墙**（只需做一次，需要你自己输 sudo 密码）：

```bash
sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp
```

**AUT 下怎么停**（没有使能键可以松）：

- 程序窗口里按 `q`，或者终端里 Ctrl-C：机器人停在当前指令；
- smartPAD 上按 STOP 键，或者拍急停：最直接。之后 FRI 会断开，要按第 3 节重启驱动和 LBRServer。

---

## 3. 开机和驱动（终端 R）

1. 控制柜上电，smartPAD 钥匙开关转到 **AUT**。
2. 笔记本连机器人网络：

```bash
nmcli con up kuka-fri && ping -c 3 192.168.10.10
```

3. 确认没有别的驱动在跑（没有输出才对）：

```bash
ss -ulpn | grep 30200
```

4. 启动驱动（默认 ROS 域；这条命令会打开一个名为 R driver 的终端，日志存到 `results/live_<日期>/R_driver.log`）：

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration
scripts/open_windows.sh robot
```

   R 终端每秒出现一行 `Awaiting robot heartbeat` 是正常的。**驱动一定要在 LBRServer 之前启动。**

5. smartPAD：Applications → `LBRServer`，对话框依次选 `10`（ms）→ `192.168.10.11` → `POSITION_CONTROL` → `POSITION`，**按一次 Start**，不用一直按住。
6. R 终端出现 `COMMANDING_ACTIVE` 后，另开一个终端确认：

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration && source env.sh
ros2 topic echo --once /lbr/state
```

   应该看到 `session_state: 4`（COMMANDING_ACTIVE）和 `operation_mode: 2`（AUT）。

---

## 4. 相机（终端 C）

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration && source env.sh
scripts/camera.sh
```

- 日志里要看到 `Device Serial No: 337122300149` 和 **`Device USB type: 3.2`**。出现 2.1 就停下，换插口重来。
- 设置：彩色 1280 × 720，深度 848 × 480 并对齐到彩色，High Accuracy 深度预设。

---

## 5. 这台相机的检查（终端 D，第一次必须做）

相机对着空桌面（桌面就是检查用的平面），机械臂不要在画面中间：

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration && source env.sh
python3 scripts/camera_check.py
```

- 正常结果：
  - USB 3.2；
  - 彩色和对齐深度都约 13–15 Hz；
  - 打印出 fx、fy、cx、cy；
  - 桌面平面的 RMS 和 “expected” 同一量级（0.7 m 处约 1–2 mm）；
  - 最后一行 `camera check: OK`。
- 有 `WARNINGS` 时，每条后面写了处理办法。
- 结果存在 `results/camera_check_<时间>/`，包括这台相机的出厂内参，把结果填进第 12 节的记录表。
- 内参沿用这台相机的出厂值。第 8 节求解出的像素 RMS 不超过 0.6 px，就说明内参没有明显问题。

---

## 6. 找起始姿态（终端 D 看板，终端 J 点动）

终端 D：

```bash
python3 scripts/board_view.py --board config/board_chessboard_5x7_21mm.json --near 0.4 --far 0.8
```

终端 J（笛卡尔窗口，`--domain 0` 让它连到默认域里的驱动）：

```bash
source ~/medrob_students/scripts/env.sh
ros2 run medrob_lab_demos cartesian_jog --domain 0
```

笛卡尔窗口还没在真机上动过，第一次用时按这个顺序来：

1. 窗口信息栏里应显示 `FRI COMMANDING_ACTIVE`、`mode AUT` 和 `mirror not armed`（镜像没开时就是这样）。
2. 点 **Switch to Cartesian**，AUT 确认框点 Yes。默认速度 5 mm/s、2°/s。从这一刻起，按住按钮机器人就会动。
3. 先按住 **+Rx** 1–2 s 再松开，确认机器人慢慢转、一松开就停。如果 A6 接近 0°（11-24 停放时是 −2.2°），再按住 +Rx 约 4 s，让 A6 离开 0°。
4. 用 ±X/±Y/±Z（基座坐标系）和 ±Rx/±Ry/±Rz（绕工具自身的轴）把机器人调到下面的姿态。需要转大角度时，可以把速度调到 10°/s、移动调到 20–40 mm/s。
   - **法兰大致朝下**，板面朝上；
   - 板在放器械的区域上方，**离桌面 25–30 cm**；
   - 用 ±Rz 转 A7，让**板朝远离机器人底座的方向伸出**，手臂不挡板；
   - 再让板**倾斜 10–20°**：既避开天花板灯在板上的反光，也避开正对相机时倾斜方向判断不准的问题。
5. 终端 D 的窗口边框变绿、显示 `GOOD START POSE`。条件是：24 个角点全部可见；距离 0.4–0.8 m；视角小于 30°；板不贴近图像边缘。然后在终端 D 按 `q`。
6. 在笛卡尔窗口点 **Back to joint position**，提示应为 `the joints moved 0.0x° at the switch`。然后关掉窗口。

---

## 7. 采集（终端 H，机器人会自己动）

先只规划、不动：

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration && source env.sh
python3 scripts/handeye_collect.py --board config/board_chessboard_5x7_21mm.json --aut --dry-run
```

看输出里的三项：

- 起始姿态这一行：`24 corners`，距离约 0.42–0.55 m；
- 位姿个数（通常 16–18 个）和被规划器拒绝的个数；
- 最后一行 `lowest flange height ... relative to the start`：最多 −8 cm。加上板角下沉的约 8 cm，起点离桌面 25 cm 时最低点仍有十几厘米余量。

确认没问题后真正采集：

```bash
python3 scripts/handeye_collect.py --board config/board_chessboard_5x7_21mm.json --aut
```

1. 程序先在起始姿态检查板，然后列出计划，并显示 AUT 警告：机器人会在没有使能键的情况下运动。输入 `y`，倒计时 3 s（倒计时期间 Ctrl-C 可以取消）。
2. 机器人依次走约 16 个姿态（倾斜 15–20°、绕法线转最多 45°、平移 4–8 cm），每个姿态停 1 s，取 5 帧角点平均，全程约 1.5 分钟。速度限制：每个关节 ≤ 0.2 rad/s，肘、腕、法兰 ≤ 0.15 m/s。
3. 每个姿态打印一行。正常大致是：`24 corners`，PnP rms 0.05–0.2 px，jitter < 0.1 px。个别姿态因为板被挡住而跳过不要紧，最后至少要有 10 个。
4. 停止方法见第 2 节。以下情况程序会自动停：模式变化、FRI 掉线、跟踪误差超过 0.08 rad。
5. 结束后机器人回到起始姿态，打印 `samples in results/handeye_<时间>: N of M poses`。

**中途停了怎么接着采**：R 终端 Ctrl-C 后按 ↑、回车重启驱动，smartPAD 重新启动 LBRServer 并按一次 Start，然后：

```bash
python3 scripts/handeye_collect.py --resume results/handeye_<时间> --aut
```

已经采到的姿态不会重做。

**采完立刻看一眼铅笔线**：错开了，说明板动过，这次数据作废，拧紧后从第 6 节重来。

---

## 8. 求解（机器人不动）

```bash
python3 scripts/handeye_solve.py results/handeye_<时间>
```

逐行对照：

| 输出项 | 合格线 | mock 演练值 |
| --- | --- | --- |
| `verdict` | GOOD | GOOD |
| `samples used` | ≥ 10 | 17/17 |
| `pixel RMS` | ≤ 0.6 px | 0.125 px |
| `leave-one-out: board centre error` | 中位数 ≤ 2.5 mm，最大 ≤ 6 mm | 0.84 / 3.52 mm |
| `camera 1-sigma` | 每轴 ≤ 1.5 mm | 0.19–0.29 mm |
| `flange orientations span` | ≥ 25° | 47° |
| `D456 depth on the board: median bias` | 几毫米以内 | +3.8 mm（演练里故意加了 4.0 mm） |

判定 GOOD 就安装：

```bash
python3 scripts/handeye_solve.py results/handeye_<时间> --install
```

不是 GOOD，或者某项数字明显异常时，按下表处理（深度偏差只报告，不参与判定）：

| 原因 | 处理 |
| --- | --- |
| 可用姿态太少 | 板常被手臂挡住：转 A7 让板朝外伸，回第 6 节 |
| 留一法误差大 | 板松动（看铅笔线）或者相机被碰过：拧紧、确认相机没动，从第 6 节重来 |
| 像素 RMS 大 | 反光、模糊或板翘曲：调整倾斜角避开灯光，检查板是否平；仍然大，再怀疑这台相机的出厂内参 |
| 姿态的转动范围太小 | 起始姿态离关节限位太近，很多姿态被规划器拒绝：换一个更舒展的起始姿态 |
| 深度偏差很大 | 格子尺寸不对（输错 1 mm，0.7 m 处距离就差 33 mm），或者深度预设不对：先拿尺子再量一次格子，确认用的是 `camera.sh`（不带 `work`） |

---

## 9. 验证（机器人会动）

在 6 个没参与标定的新姿态上检查（AUT：输入 `y`，倒计时 3 s）：

```bash
python3 scripts/handeye_verify.py --move --aut
```

- 合格：板中心误差中位数 ≤ 3 mm、最大 ≤ 6 mm。mock 演练是 1.06 / 1.88 mm。
- 再开实时叠加看一眼（机器人不动）：

```bash
python3 scripts/handeye_verify.py
```

   画面上黄色是按标定结果画出的机器人骨架，红色是预测的板，应当和实际图像对齐。按 `q` 退出。

把相机位姿发布到 ROS（之后其他程序可以直接用基座坐标）：

```bash
bash results/handeye_<时间>/solve_<时间>/static_tf.sh
```

---

## 10. 用器械做一次独立检查（机器人不动，不需要夹爪）

1. 把一件器械平放在绿布上（金属反光少一些）。
2. 运行：

```bash
python3 scripts/instrument_probe.py
```

3. 在画面上依次点器械的两端：程序给出两点距离和基座坐标。金属尖端测不到深度（显示 `no depth here`）时，点在紧挨尖端的绿布上。
   - 距离和尺子量的长度应在 ±2–3 mm 以内；
   - 器械的 z 坐标应接近桌面高度（机器人底座也装在这张桌子上，所以接近 0）；
   - 在不同位置各放一次，看坐标变化和实际移动是否一致。

---

## 11. 收尾

- 关闭顺序：各程序按 `q`；smartPAD 停止 LBRServer；R 终端 Ctrl-C；最后关相机。
- 相机位置做标记：在三脚架脚下贴胶带，拍一张整体照片。
- **之后什么时候要重做**：
  - 相机被挪动或碰到：从第 6 节重做；
  - 换了另一台相机：从第 4 节重做；
  - 板拆下再装回：不用重做（板的位置每次都会重新解出，相机位姿不变）；
  - 换分辨率或深度预设：不用重做。
- 之后用悬停演示时，机器人驱动在默认域，要加 `--robot-domain 0`（它默认找域 30）。

---

## 12. 记录表（标定当天填）

| 项 | 数值 |
| --- | --- |
| 日期、时间 | |
| 相机序列号 / USB 口 / `Device USB type` | 337122300149 / / |
| 相机检查：彩色和深度帧率、平面 RMS（实测 / expected）、结论 | |
| 起始姿态：板离相机距离 / 视角 / 离桌面高度 | |
| 计划位姿数 / 实际采到 | |
| pixel RMS | |
| 留一法板中心误差（中位数 / 最大） | |
| camera 1-sigma（mm） | |
| flange orientations span（°） | |
| 深度偏差（mm） | |
| 验证：板中心误差（中位数 / 最大） | |
| 器械长度检查：程序 / 尺子 | |
| 铅笔线是否错开 | |
| 结果文件夹 | `results/handeye_<时间>` |
