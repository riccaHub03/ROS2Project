# 真机分拣单元：相机设置、内参检查、手眼标定

到实验室照着做：[RUNSHEET_zh.md](RUNSHEET_zh.md)（操作单）。本文件是完整说明。

做法：RealSense D456 固定在机器人对面（eye-to-hand），ChArUco 标定板装在 iiwa 7 的法兰上。机器人自己走约 16 个位姿，程序算出相机在机器人底座坐标系 `lbr_link_0` 里的位姿，交给分拣流程使用。

| 步骤 | 要不要机器人 | 大约用时 |
| --- | --- | --- |
| 0 准备：打印、装板、网络 | 装板时要 | 20 min（只做一次） |
| 1 相机安装和检查 | 不要 | 15 min |
| 2 内参检查 | 不要 | 5 min |
| 3 手眼采集 | 要，T1，一个人一直按住约 1.5 min | 10 min |
| 4 求解 | 不要 | 1 min |
| 5 验证 | 要，T1，一直按住约 40 s | 5 min |

### 分拣项目在真机上要做的标定

范围（2026-11-23 定）：现在必要、也做得了的是下面三项，本文档的工具全部覆盖。

| # | 标定 | 给分拣流程提供什么 | 做法 | 状态（2026-11-23） |
| --- | --- | --- | --- | --- |
| 1 | 彩色相机内参 | 像素和视线方向的对应关系 | `intrinsics_check.py`（第 2 步） | 已做：三次共 75 个视角，保留出厂内参 |
| 2 | 深度质量 | 深度噪声和偏差 | `camera_check.py`、`depth_health.py`；手眼求解时顺带测板上的深度偏差 | 已做：1.21 m 处 2.96 mm，和 D456 模型的 2.89 mm 一致 |
| 3 | 相机 ↔ 机器人底座（手眼） | 相机在 `lbr_link_0` 里的位姿 | 第 3–5 步 | 工具就绪，等标定板装上法兰 |

现在不做的：

| 标定 | 原因 |
| --- | --- |
| 负载数据 | 不需要：机器人用关节位置控制 |
| 工具坐标系和夹爪 | 夹爪暂时还不能用 |
| 桌面平面、相机和机器人的时间差、光学跟踪仪 ↔ 机器人、安全裕度的统计标定 | 现阶段不需要，分拣流程以后用到时再定 |

下面所有命令都在本目录执行。**每个新终端先执行**：

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration
source env.sh
```

`env.sh` 加载 ROS 2 Humble 和 FRI 1.16 版的 lbr-stack，并设置本机的 DDS 配置。没有这份配置时，1280×720 的相机帧大部分会丢；没 source 的终端也看不到其他终端的节点。

## 0. 一次性准备

### 0.1 打印标定板

1. 打印 [board/charuco_A4_4x6_45mm.pdf](board/charuco_A4_4x6_45mm.pdf)。用 A4 纸，打印设置选“实际大小 / 100%”，不要选“适合页面”。
2. 用尺子量两处：
   - 板下方的刻度条应为 100 mm；
   - 横向 4 个格子合计应为 180 mm。
3. 如果 4 格不是 180 ± 0.5 mm，用“量到的长度 ÷ 4”作为单格边长，在第 2、3 步和 `board_view.py` 的命令后面加上，例如 `--square-mm 44.8`。之后的求解和验证会从采集记录里读取，不用再加。
4. 把纸整张贴平在硬板上（3–5 mm 亚克力、铝板或泡沫板）：不起泡、不翘边。尽量用哑光纸，避免反光。

有 A3 打印机时可以用 A3 版 [board/charuco_A3_5x7_50mm.pdf](board/charuco_A3_5x7_50mm.pdf)，所有命令加 `--board config/board_A3_5x7_50mm.json`。A3 版远处检测更稳，但 A4 已经够用（见第 8 节）。

### 0.2 把标定板装到机器人上

- 印刷面朝外，大致和法兰面平行，也就是朝法兰的 z 轴方向。可以用转接板固定在法兰上，也可以固定在夹爪外侧。
- **必须牢固**：机器人转动和停下时，板不能晃，也不能滑。
- 位置和角度不用量，求解时会和相机位姿一起算出来。
- 不需要专门的法兰件：螺丝、卡箍、扎带加垫块、3D 打印的小支架都可以，只要牢固。不要固定在夹爪手指上，手指不通电时可能会晃。
- 平面用现成的亚克力板或铝板。3D 打印的大平板容易翘，而且 A4 板一般放不进打印平台；3D 打印只适合做连接用的小支架。
- 不要遮住格子。板边和夹爪手指之间留出间隙，免得转动时相碰。
- 板中心离法兰面超过约 10 cm 时（例如装在夹爪外侧），第 3 步的采集命令加 `--pivot 0 0 <距离，单位 m>`，例如 `--pivot 0 0 0.15`。这样倾斜动作绕板中心附近转，板不容易移出画面。粗估即可。

### 0.3 笔记本连机器人（第 3、5 步要用）

笔记本通过扩展坞的网口连到控制柜的 X66 口，然后执行：

```bash
sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp   # 放行 FRI，只需一次
nmcli con up kuka-fri                                              # 笔记本有线 IP 192.168.10.11/24
ping -c 3 192.168.10.10                                            # 控制柜 X66，必须能通
```

## 1. 相机安装和检查

### 1.1 位置

和分拣仿真里的布置一致：

- 相机放在机器人对面的桌边，镜头高于桌面约 0.9 m，向下 55–60° 看向工作区；机器人在画面的后方。
- 镜头到最近的器械至少 0.6 m（D456 深度的最近量程约 0.52 m），到工作区中心约 1.0–1.1 m。
- 用三脚架或夹具锁紧。**标定之后相机不能再动**；碰过或挪过，就要重做第 3–5 步。

### 1.2 连接

USB-C 线直接插在笔记本的 USB 3 口上，不要经过扩展坞，也不要插 USB 2 口。

### 1.3 启动相机（终端 C）

```bash
scripts/camera.sh
```

- 先打印一行设备信息，应为 `Intel RealSense D456`、固件 5.17.x、USB 3.2。之后节点开始发布图像。
- 这个配置是彩色 1280×720@15，深度 848×480@15 并对齐到彩色，深度用 High Accuracy 预设。
- 分拣时用 `scripts/camera.sh work`，深度改用 High Density 预设，填充更多。
- 标定结果和分辨率、预设无关，两种设置都能用。

### 1.4 检查（另开一个终端）

先让镜头对着桌面或墙，距离 0.6–1.2 m，画面中间是一块平面。然后：

```bash
python3 scripts/camera_check.py
```

- 正常结果：
  - USB 3.2；
  - 彩色和对齐深度都约 15 Hz；
  - 打印出 fx、fy、cx、cy；
  - 平面 RMS 和“expected”同一量级（1 m 处约 2 mm）；
  - 最后一行 `camera check: OK`。
- 有 `WARNINGS` 时，每条后面写了怎么处理。
- 结果保存在 `results/camera_check_<时间>/`，包括出厂内参和一张彩色、一张深度截图。

### 1.5 可选：深度自检

只在 `camera_check` 提示深度噪声偏大时做。

1. 先在终端 C 按 Ctrl-C 停掉相机，因为同一时间只能有一个程序打开相机。
2. 镜头对着有纹理的平面（桌面、墙），0.5–1 m，平面要占满大部分画面，保持不动。
3. 运行：

   ```bash
   ~/ros2_workspaces/humble/third_party/venv_m3t_l2/bin/python scripts/depth_health.py
   ```

4. 看 Intel 的健康值：
   - |h| < 0.25：良好；
   - 0.25–0.75：可以改善；
   - \> 0.75：建议重新标定。
5. 默认只读，不改相机。加 `--write` 并输入 `yes` 才会把新表写进相机。写完后重新运行 `scripts/camera.sh`。

## 2. 内参检查（不需要机器人）

```bash
python3 scripts/intrinsics_check.py
```

**怎么拿板**：手持标定板，离镜头 0.35–0.6 m（彩色相机没有最近距离限制），朝不同方向倾斜 20–45°，也要放到画面的四个角附近，每个位置停 1 秒。

**窗口里**：
- 左上角的 3×3 小方格表示画面各区域的覆盖情况，变绿就够了；
- 程序自动抓取视角，凑满 25 个结束；
- `c` 手动抓取，`d` 删除上一张，`q` 提前结束。

**结果**：
- `decision: keep the FACTORY intrinsics`：用出厂内参，不用做别的；
- `decision: OWN intrinsics are clearly better -> …/intrinsics_own.json`：第 3 步的命令加 `--intrinsics <这个路径>`。采集记录会存下这组内参，求解和验证直接沿用。

判据：自标定和出厂内参的差超过 3 倍标准差、且超过 2 px，同时在留出的视角上不变差，才改用自标定。只看单张图的重投影误差不够：每张图的位姿会吸收大部分内参误差（第 8 节有测试）。

## 3. 手眼标定：采集（T1）

### 3.1 用 smartPAD 找起始姿态（不需要 FRI）

相机在终端 C 运行着。另开终端：

```bash
python3 scripts/board_view.py
```

在 T1 下点动机器人，直到窗口边框变绿、显示 `GOOD START POSE`，然后按 `q` 关窗口。条件如下：

- 所有格子都在画面里，离画面边缘有一段距离；
- 板离相机 0.6–1.1 m；
- 板大致正对相机，夹角小于 30°；
- 板在桌面和桌上物品上方 25–40 cm；
- 板和机械臂周围 30 cm 内没有东西。

之后机器人会在这个姿态附近活动：倾斜最多 ±20°，绕板法线转最多 ±45°，平移最多 8 cm，最低处比起始姿态低不超过 8 cm。

### 3.2 启动驱动和 LBRServer

第一次用本电脑控制机器人时，可以先按 [demo_motion/README_zh.md](demo_motion/README_zh.md) 跑一遍运动 demo，熟悉下面的启动顺序。

1. 终端 R：

   ```bash
   ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7
   ```

   每秒出现一行 `Awaiting robot heartbeat ...`。**驱动一定要在 LBRServer 之前启动。**
   示教器重启过、或 LBRServer 停过以后，驱动打印 `LBR left COMMANDING_ACTIVE` 后不会自己退出，也不会再连接机器人：这时要在终端 R 里 Ctrl-C 重启驱动。
2. smartPAD 上，在 Applications 里选 `LBRServer`。对话框依次选：`10`（ms）→ `192.168.10.11` → `POSITION_CONTROL` → `POSITION`。
3. 按住使能键（中间档），同时按住 Start，直到第 3.3 节结束。终端 R 出现 `COMMANDING_ACTIVE` 就是连上了。

**AUT 模式**（一个人）：启动 LBRServer 时按一次 Start，不用按住。第 3、5 步和运动 demo 的命令都要加 `--aut`，否则程序拒绝运动。每次运动前要输入 `y`（`--yes` 在 AUT 下不起作用），之后倒计时 3 s；运行中模式一变就停。停止方法：笔记本上 `q` 或 Ctrl-C，或者 smartPAD 的 STOP 键、急停。开始前确认机械臂可达范围内没有人，急停在手边。

### 3.3 采集（终端 H，一直按住使能键和 Start）

```bash
python3 scripts/handeye_collect.py          # 第 2 步若要自标定内参，加 --intrinsics <路径>
```

1. 程序先在起始姿态检查标定板，然后列出计划：位姿个数、每段用时、总时长（约 90 s）、法兰最低点。
2. 输入 `y` 后机器人开始走。每到一个位姿，停 1 s，取 5 帧的角点平均，终端打印一行：角点数、距离、重投影残差。
3. 窗口里能看到相机画面和进度。全部走完后机器人回到起始姿态，打印 `samples in results/handeye_<时间>`，这时才能松手。

**运动限制**：
- 每个关节 ≤ 0.2 rad/s；
- 肘、腕、法兰 ≤ 0.15 m/s（T1 监控的是 0.25 m/s）；
- 关节离限位至少留 8°。

**自动停止的条件**：
- 关节状态中断超过 0.25 s；
- FRI 会话离开 COMMANDING_ACTIVE；
- 指令和实测相差 0.08 rad 以上。

**随时可以停**：
- 松开使能键：机器人立即停；
- 窗口里按 `q` 或 Ctrl-C：机器人停在当前指令。

**中途停了怎么继续**：松手后驱动会打印 `LBR left COMMANDING_ACTIVE. Please re-run lbr_bringup` 并退出。

1. 终端 R 里 Ctrl-C，按 ↑ 回车，重启驱动；
2. smartPAD 上重新启动 LBRServer，按住使能键和 Start；
3. 运行 `python3 scripts/handeye_collect.py --resume results/handeye_<时间>`。已采的位姿会跳过。

## 4. 求解（不需要机器人）

```bash
python3 scripts/handeye_solve.py results/handeye_<时间>
```

输出的几行含义：

| 输出 | 含义 | GOOD 的要求 |
| --- | --- | --- |
| `verdict` | 总结论，CHECK 时括号里写出原因 | 下面各项都满足 |
| `samples used` | 用了几个位姿；残差特别大的位姿会被自动剔除并列出 | ≥ 10 |
| `camera … in lbr_link_0` | 相机彩色光学坐标系在底座坐标系里的位置 | 和卷尺量的大致相符 |
| `pixel RMS` | 模型预测的角点和图像上角点的差 | ≤ 0.6 px |
| `camera 1-sigma` | 相机位置的统计不确定度 | 每轴 ≤ 1.5 mm |
| `leave-one-out` | 每次去掉一个位姿重算、再预测这个位姿时，板中心的误差 | 中位数 ≤ 2.5 mm，最大 ≤ 6 mm |
| `flange orientations span` | 各位姿法兰朝向的最大夹角 | ≥ 25° |
| `D456 depth on the board` | D456 深度和由彩色图算出的板平面之差 | 不参与判断；0.8 m 处几毫米属正常，超过 10 mm 做 1.5 节的深度自检 |

- 结果保存在 `results/handeye_<时间>/solve_<时间>/`：`handeye.json`、`summary.txt`、`static_tf.sh`，以及检测角点（绿圈）和模型角点（红叉）的叠图。
- 结论是 GOOD 时，设为当前标定：

  ```bash
  python3 scripts/handeye_solve.py results/handeye_<时间> --install
  ```

  它写入 `config/handeye_current.json`。原来的文件会先备份到 `config/history/`。

## 5. 验证（T1，按住约 40 s）

驱动、LBRServer 和相机照第 3.2 节运行，标定板仍在法兰上。

```bash
python3 scripts/handeye_verify.py --move
```

机器人去 6 个**没用于标定**的新位姿，最后回到原处。程序比较模型预测的板和图像上实际的板：

- 板中心误差中位数 ≤ 3 mm、最大 ≤ 6 mm：GOOD；
- 否则：CHECK。

不加 `--move` 是实时叠加模式，机器人不动，只要驱动在 COMMANDING_ACTIVE 就能看：

- 黄色骨架应该落在机械臂上；
- 红叉应该落在绿圈上。

## 6. 结果怎么用

`config/handeye_current.json` 里的主要字段：

- `T_base_color_optical`：`camera_color_optical_frame` 在 `lbr_link_0` 里的位姿（4×4 矩阵、xyz、四元数 xyzw、rpy）。对齐到彩色的深度图和点云都在这个坐标系里。
- `T_base_camera_link`：相机本体坐标系，从 realsense2_camera 发布的出厂外参换算得到。
- `K`、`D`：采集时用的内参。
- `T_flange_board`：标定板在法兰上的位姿，只在验证时用。
- `metrics`：第 4 节表里的所有数。
- `sim_world`：同一个位姿换到分拣仿真的世界坐标系（仿真里机器人底座在 (0.02, −0.10, 0.202) m，坐标轴同向）。**使用前先核对真实桌面高度和仿真是否一致。**

要在 ROS 里发布这个位姿，运行 `bash results/handeye_<时间>/solve_<时间>/static_tf.sh`。它发布 `lbr_link_0 → camera_link`，相机的各个坐标系就都接到机器人上了。

什么时候要重做：

| 情况 | 要做什么 |
| --- | --- |
| 相机被碰过或挪过 | 重做第 3–5 步 |
| 标定板拆装过 | 不用重做（板只在标定时用） |
| 换了分辨率或深度预设 | 不用重做 |

## 7. 出问题时

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `camera.sh` 打印 `No device detected` | 线没插好；或者别的程序占着相机（realsense-viewer、`depth_health.py`） | 重插 USB 3 口；关掉其他程序 |
| `camera_check` 报彩色低于 12 Hz | 走了 USB 2；或者有终端没 source `env.sh` | 换口、换线；每个终端都 source |
| `intrinsics_check` 不抓图 | 板没停稳、格子不够、和前面的视角太像 | 停稳 1 s，换个角度；或者按 `c` |
| `board not usable at the start pose` | 起始姿态下标定板不完整或太远 | 用 `board_view.py` 重新找 |
| `robot not ready` | 驱动没启动、LBRServer 没启动、没按住；或驱动终端没 source `env.sh` | 按第 3.2 节检查 |
| `STOPPED: tracking error …` | 机器人没跟上（碰到东西，或被安全配置限速） | 检查周围，从起始姿态重来，或用 `--resume` |
| 很多位姿 `skipped (board not detected)` | 起始姿态太远、太斜，或板在画面边缘 | 换起始姿态；或用 A3 板 |
| 求解报 `flange orientations span` 太小 | 规划器丢掉的位姿太多，起始姿态靠近关节限位 | 换一个腕部关节（A6）离限位更远的起始姿态 |
| 求解 GOOD，验证却误差大 | 采集到验证之间，标定板滑了或相机动了 | 加固后重做第 3–5 步 |

## 8. 这套工具测过什么

**还没在真相机和真机上跑过**，下面都是离线和 mock 测试。第一次上真机时，看着第一段运动再继续。

1. **选标定板**（`tests/board_sweep.py`）。渲染 D456 风格的图像：1280×720，fx 644，带畸变、模糊和噪声；距离 0.6–1.3 m，倾斜 0–50°；每种设置 12 次。

   | 板 | 整体成功率 | 距离 ≥ 1.15 m | 倾斜 50° | 单帧位置误差 |
   | --- | --- | --- | --- | --- |
   | A4 5×7、35 mm | 0.85 | 0.67 | 0.67 | 1.9 mm |
   | **A4 4×6、45 mm（默认）** | 0.97 | 0.94 | 0.88 | 1.7 mm |
   | A3 5×7、50 mm | 0.98 | 0.96 | 0.92 | 1.4 mm |

2. **合成的端到端测试**（`tests/synthetic_handeye.py`）。相机在仿真布置的位置。“真实”机器人每个关节有 0.3 mm、0.02° 的模型误差，关节读数噪声 1e-4 rad；求解器用的是名义模型。4 个随机种子下，工作区内点的误差平均 0.8–1.8 mm、最大 1.5–2.5 mm。机器人模型无误差时平均 0.55 mm。仿真里假设的外参误差是每轴 1.5 mm、0.2°。
3. **mock 彩排**（`tests/mock_e2e.sh`）。lbr-stack mock 硬件，加上一个按真值渲染的假相机（`tests/fake_camera.py`），实际跑一遍采集、求解、验证。结果：
   - 16/16 个位姿；
   - 结论 GOOD；
   - 工作区内点误差平均 0.74 mm、最大 1.19 mm；
   - 故意加的 +4.0 mm 深度偏差，测出 +4.1 mm；
   - held-out 验证的板中心误差中位数 0.48 mm。
4. **内参检查**（`tests/intrinsics_offline_test.py`）。出厂内参准确时，判为保留出厂；出厂 fx 偏 6 px、cx 偏 5 px 时，判为改用自标定（偏差约 5σ）。
5. **修过的一个问题**：OpenCV 4.11 的 ChArUco 检测器给出的角点，相对 `projectPoints` 用的像素中心约定，x、y 都偏 +0.5 px（在精确生成的板图上测出 0.49 px）。这相当于主点偏了半个像素，0.8 m 处会让相机位置偏约 0.6 mm。`calib/board.py` 在检测后再做一次 `cornerSubPix`，偏差降到 0.005 px 以内。

## 9. 文件一览

| 文件 | 作用 |
| --- | --- |
| [env.sh](env.sh) | 每个终端先 source |
| [scripts/camera.sh](scripts/camera.sh) | 启动 D456（`calib` / `work`） |
| [scripts/camera_check.py](scripts/camera_check.py) | 第 1 步：设备、帧率、内参存档、平面深度噪声 |
| [scripts/depth_health.py](scripts/depth_health.py) | 1.5 节：深度片上自检（默认只读） |
| [scripts/intrinsics_check.py](scripts/intrinsics_check.py) | 第 2 步：内参检查 |
| [scripts/board_view.py](scripts/board_view.py) | 3.1 节：找起始姿态 |
| [scripts/handeye_collect.py](scripts/handeye_collect.py) | 3.3 节：自动采集 |
| [scripts/handeye_solve.py](scripts/handeye_solve.py) | 第 4 步：求解、报告、`--install` |
| [scripts/handeye_verify.py](scripts/handeye_verify.py) | 第 5 步：held-out 验证或实时叠加 |
| [scripts/make_board.py](scripts/make_board.py) | 重新生成标定板 PDF |
| [calib/](calib/) | 公共代码：标定板检测、iiwa7 运动学（读 lbr-stack 的模型 [config/iiwa7_lbr_stack.urdf](config/iiwa7_lbr_stack.urdf)）、位姿规划、求解器、ROS 接口 |
| [tests/](tests/) | 第 8 节的测试；结果在 [results/tests/](results/tests/) |
| [config/handeye_current.json](config/) | 当前标定（第一次 `--install` 后才有） |
| [slides/calibration_real_cell_iiwa_d456.pptx](slides/calibration_real_cell_iiwa_d456.pptx) | 英文讲解 deck（20 页）：为什么要标定、要做哪些标定、内参/深度/手眼原理、程序用法、从本电脑控制机器人、测试结果；`slides/build.sh` 重新生成；中文讲稿 [slides/SPEECH_zh.md](slides/SPEECH_zh.md) |
| [RUNSHEET_zh.md](RUNSHEET_zh.md) | 真机操作单：接相机、相机检查、运动 demo、手眼标定，按顺序打勾 |
| [scripts/instrument_probe.py](scripts/instrument_probe.py) | 器械参照：在相机画面里点器械两端，量长度；有手眼标定后显示底座坐标（机器人不动） |
| [scripts/open_windows.sh](scripts/open_windows.sh) | 在桌面上打开带环境的终端：`camera`（相机 + 检查 + 器械参照）、`robot`（驱动）、`shell` |
| [calib/safety.py](calib/safety.py) | T1 和 AUT 的运动联锁：AUT 需要 `--aut`、输入 `y`、倒计时 3 s；运行中模式变化就停 |
| [RUNSHEET_zh.md](RUNSHEET_zh.md) 之外的测试 | `tests/aut_interlock_test.sh`（AUT 联锁）、`MODE=AUT bash tests/mock_e2e.sh`（AUT 下的手眼全流程彩排） |
| [demo_motion/](demo_motion/) | 运动 demo：用本电脑写程序控制 iiwa 7（[demo_motion/README_zh.md](demo_motion/README_zh.md)） |

## 10. 实验室实际用的标定板（2026-11-24）

| 项 | 值 |
| --- | --- |
| 图案 | 黑白棋盘格 **5 × 7 格，4 × 6 个内角点**，一格 **21 mm**（用尺子量），图案区 105 × 147 mm，四个角都是黑格（2026-11-30 重新数过；11-24 记成了 5 × 8，那是一次把板边当成角点的误检） |
| 配置文件 | [config/board_chessboard_5x7_21mm.json](config/board_chessboard_5x7_21mm.json)，所有命令加 `--board config/board_chessboard_5x7_21mm.json` |
| 材料 | 3D 打印板，平贴在法兰端面上，用一颗螺丝穿过舌片固定在一个法兰孔上 |
| 朝向 | **印图案的一面朝向机械臂**（从法兰端面那侧只看得到板背面）。采集时法兰要大致背对相机，例如法兰朝下、略向机器人底座倾斜，相机才看得到图案 |
| 偏心 | 板心离法兰轴约 10 cm，板角最远约 20 cm。A7 转动时板绕法兰轴甩动几厘米，在相机视野里问题不大 |
| 方向 | 5 × 7 是奇数 × 奇数，转半圈后图案完全一样，检测器无法靠颜色分辨方向。采集程序在起始姿态记下板的方向，之后每一帧都按这个方向排列角点；采集时板绕法线最多转 45°，不会混淆。板的坐标系整体转半圈只会被“板相对法兰的位姿”吸收，相机位姿不受影响 |
| 检测测试 | `tests/chessboard_test.py` 里的 5 × 7、21 mm 板：0.85 m 处 14 种视角没有一次方向错；倾斜 25° 的视角单帧误差 ≤ 0.52°、≤ 1.4 mm。**正对相机的视角单帧误差可达 2.3°、5 mm**（小平面靶正对时倾斜方向难以确定），求解时在全部角点像素上联合优化会消掉它；起始姿态最好让板略微倾斜（10–25°） |

注意：

- 相机现在装在桌面上方约 0.72 m 处往下看（11-24 录像）：法兰朝下、板面朝上，板离桌面 25–30 cm，离相机约 0.42–0.55 m，一格约 25–32 像素。`board_view` 要加 `--near 0.4 --far 0.8`，否则它的默认范围 0.6–1.1 m 永远不会变绿。完整的实机步骤见 [HANDEYE_REAL_PROCEDURE_20261130_zh.md](HANDEYE_REAL_PROCEDURE_20261130_zh.md)。
- 只有一颗螺丝。采集前拧紧，并在舌片和法兰上画一条笔线；采集后线没错开，说明板没转动。求解结果里的留一法板中心误差（中位数 > 2.5 mm 判不合格）也会暴露板的松动。
- 板是 3D 打印的，要检查是否翘曲：板平放在桌上不应有缝。求解报告里的像素 RMS 明显大于 0.5 px 时，也要怀疑这一点。
- 标定结果里的 `T_flange_board`（板相对法兰的位姿）会被悬停演示 `demo_hover/hover_cli.py` 用来检查板的四个角离桌面的距离。

### 手眼标定（一个人、AUT，2026-11-30 起的做法）

**一键向导（2026-12-02 起）**：`bash handeye_oneclick.sh`（或桌面 / 应用菜单里的"手眼标定向导"）打开窗口 H，按下面这些命令的顺序一步步带着做，并且检查每一步的结果。相机、驱动、看板、点动窗口由向导在需要时自己打开。文件都放在 `results/handeye_day_<日期>/`，包括第 11 步自动生成的记录表。中途退出后用 `--from <步号>` 接着做。`--mock` 用假机器人和假相机演练；自动测试是 `tests/wizard_mock_test.py`。（12-03 起）求解判定 GOOD 后，向导把相机在基座下的 4×4 齐次变换（`T_base_camera`、它的逆、`T_base_camera_link`）写成 `相机-基座齐次变换_T_base_camera_<时间>.txt`，并自动打开结果文件夹。不再问板离桌面的高度。向导开的窗口都有标题（H 向导、C 相机、R 驱动、D 看板、J 笛卡尔点动），程序结束后标题后面加“（已结束）”。

和 11-24 AUT 启动记录一致：用标定目录自己的驱动，**默认 ROS 域，不设 `ROS_DOMAIN_ID`**；镜像的三个窗口不开（两套驱动都占 UDP 30200）。完整的实机步骤（准备、相机检查、起始姿态、采集、求解、验证、记录表）见 [HANDEYE_REAL_PROCEDURE_20261130_zh.md](HANDEYE_REAL_PROCEDURE_20261130_zh.md)。命令摘要：

```bash
cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration
scripts/open_windows.sh robot            # 终端 R：驱动；然后 smartPAD 启动 LBRServer，AUT 按一次 Start
source env.sh
scripts/camera.sh                        # 终端 C：相机（日志要有 Device USB type: 3.2）
python3 scripts/camera_check.py          # 终端 D：这台相机（337122300149）的第一次检查
python3 scripts/board_view.py --board config/board_chessboard_5x7_21mm.json --near 0.4 --far 0.8
python3 scripts/handeye_collect.py --board config/board_chessboard_5x7_21mm.json --aut --dry-run
python3 scripts/handeye_collect.py --board config/board_chessboard_5x7_21mm.json --aut
python3 scripts/handeye_solve.py results/handeye_<时间>
python3 scripts/handeye_solve.py results/handeye_<时间> --install
python3 scripts/handeye_verify.py --move --aut
```

点动到起始姿态用笛卡尔窗口：`source ~/medrob_students/scripts/env.sh && ros2 run medrob_lab_demos cartesian_jog --domain 0`，到位后点 Back to joint position。
