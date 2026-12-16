#!/usr/bin/env bash
# Step-by-step wizard for the eye-to-hand calibration of the real cell (iiwa 7 + fixed RealSense + 5x7 chessboard
# of 21.45 mm squares on the flange), one person, AUT. Started by ../handeye_oneclick.sh (which opens it in its own window and
# logs everything); it runs the existing tools in the order of HANDEYE_REAL_PROCEDURE_20261130_zh.md:
#   0 checks  1 camera node (window C)  2 camera check  3 driver + LBRServer (window R)  4 start pose (windows D, J)
#   5 plan (dry run)  6 collect (robot moves)  7 solve + install, write the 4x4 camera-base transform and open the
#   result folder  8 verify (robot moves)  9 instrument check (optional)
#   10 wrap-up (recording pose, close driver and camera)  11 record sheet
# Every motion is done by handeye_collect.py / handeye_verify.py with --aut: they ask for y and count down 3 s.
# State (folders, numbers) is kept in DAY/wizard_state.env, so the wizard can be restarted with --from N.
#   bash scripts/handeye_wizard.sh --day DIR [--from N] [--mock]
#   --mock: lbr-stack mock hardware + fake camera + fake AUT state in ROS domain 78; nothing installed into config/.
#   WIZ_NOWIN=1: no windows (automatic mock test; answers from stdin).
C="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$C" || exit 1
source env.sh >/dev/null
set -o pipefail

DAY="" ; FROM=0 ; MOCK=0
while [ $# -gt 0 ]; do
  case "$1" in
    --day) DAY="$2"; shift 2 ;;
    --from) FROM="$2"; shift 2 ;;
    --mock) MOCK=1; shift ;;
    *) echo "usage: $0 --day DIR [--from N] [--mock]"; exit 2 ;;
  esac
done
[ -n "$DAY" ] || { echo "need --day DIR"; exit 2; }
mkdir -p "$DAY"
DAY="$(cd "$DAY" && pwd)"
STATE="$DAY/wizard_state.env"
NOWIN="${WIZ_NOWIN:-0}"
BOARD="config/board_chessboard_5x7_21mm.json"
VISARG=() ; VVISARG=()                 # line-of-sight check (planner, verification): on, with config/handeye_current.json
SERIAL_EXPECTED="337122300149"
export CALIB_RESULTS="$DAY"            # camera_check, handeye_collect, handeye_verify, instrument_probe write here
if [ "$MOCK" = 1 ]; then
  export ROS_DOMAIN_ID=78
  ENVLINE="export ROS_DOMAIN_ID=78 CALIB_RESULTS='$DAY'"
  NEAR=0.4; FAR=1.1                    # the fake camera hangs about 0.9 m from the board (sim mount)
  export MOCK_BOARD="$BOARD" MOCK_MOUNT=arm
  VISARG=(--visibility-calib none) ; VVISARG=(--no-visibility)   # the fake camera does not render the arm
else
  DOMAIN_BEFORE="${ROS_DOMAIN_ID:-}"
  unset ROS_DOMAIN_ID                  # default domain, like the 11-24 AUT run
  ENVLINE="unset ROS_DOMAIN_ID; export CALIB_RESULTS='$DAY'"
  NEAR=0.4; FAR=0.8
fi
OPEN_WINDOWS=()

# ------------------------------------------------------------------ output helpers
hdr()  { printf '\n\033[1;36m==== 第 %s 步：%s ====\033[0m\n' "$1" "$2"; }
ok()   { printf '\033[1;32m[好] %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33m[注意] %s\033[0m\n' "$*"; }
bad()  { printf '\033[1;31m[不行] %s\033[0m\n' "$*"; }
move_banner() { printf '\033[1;41;97m %s \033[0m\n' "下一条命令会让机器人自己动（AUT，没有使能键）：机械臂可达范围内没人，急停在手边。停：窗口里按 q / 这里 Ctrl-C / smartPAD STOP / 急停"; }
pause() { local _r; read -r -p "$(printf '\033[1m%s\033[0m ' "${1:-做完了按回车}")" _r || true; }
yes_no() {   # yes_no QUESTION -> 0 for y, 1 for n (or end of input)
  local r
  while true; do
    read -r -p "$(printf '\033[1m%s\033[0m [y/n] ' "$1")" r || return 1
    case "$r" in y|Y) return 0 ;; n|N) return 1 ;; esac
  done
}
ask() {      # ask VAR QUESTION -> free text (empty allowed)
  local r; read -r -p "$(printf '\033[1m%s\033[0m ' "$2")" r || r=""; printf -v "$1" '%s' "$r"
}
strip() { sed 's/\x1b\[[0-9;]*[A-Za-z]//g'; }

# ------------------------------------------------------------------ state
[ -f "$STATE" ] && source "$STATE"
st() {       # st KEY VALUE...  (remembered across restarts of the wizard)
  local k="$1"; shift; local v="$*"
  touch "$STATE"; grep -v "^$k=" "$STATE" > "$STATE.tmp"; printf '%s=%q\n' "$k" "$v" >> "$STATE.tmp"; mv "$STATE.tmp" "$STATE"
  printf -v "$k" '%s' "$v"
}

# ------------------------------------------------------------------ windows (each logs to DAY/<name>.log)
win() {      # win NAME TITLE GEOMETRY COMMAND
  local name="$1" title="$2" geom="$3" cmd="$4"
  cat > "$DAY/.cmd_$name.sh" <<EOF
ps -o pgid= -p \$\$ | tr -d ' ' > "$DAY/$name.pid"
$ENVLINE
exec $cmd
EOF
  if [ "$NOWIN" = 1 ]; then
    setsid bash -c "cd '$C'; source env.sh >/dev/null; exec bash '$DAY/.cmd_$name.sh'" > "$DAY/$name.log" 2>&1 < /dev/null &
  else
    # after the program ends the window's own shell keeps the title (Ubuntu's prompt would reset it to user@host)
    printf 'WIN_TITLE=%q\n' "$title（已结束）" > "$DAY/.rc_$name"
    cat >> "$DAY/.rc_$name" <<'EOF'
[ -f ~/.bashrc ] && source ~/.bashrc
PS1="\[\e]0;${WIN_TITLE}\a\]${PS1#*\\a\\]}"
EOF
    cat > "$DAY/.win_$name.sh" <<EOF
cd "$C"; source env.sh >/dev/null
echo "== $title   （日志 $DAY/$name.log）"
script -qfc "bash '$DAY/.cmd_$name.sh'" "$DAY/$name.log"
echo; echo "（这个窗口里的程序已经结束，可以关掉这个窗口）"; exec bash --rcfile "$DAY/.rc_$name"
EOF
    gnome-terminal --title="$title" --geometry="$geom" -- bash "$DAY/.win_$name.sh"
  fi
  for _ in $(seq 50); do [ -s "$DAY/$name.pid" ] && break; sleep 0.1; done
}
alive() { local pg; pg="$(cat "$DAY/$1.pid" 2>/dev/null)" || return 1; [ -n "$pg" ] && kill -0 -- "-$pg" 2>/dev/null; }
stop_win() { # stop_win NAME: Ctrl-C to the window's program (whole process group), then TERM, then KILL
  local pg; pg="$(cat "$DAY/$1.pid" 2>/dev/null)" || return 0
  if [ -n "$pg" ] && kill -0 -- "-$pg" 2>/dev/null; then
    kill -INT -- "-$pg" 2>/dev/null
    for _ in $(seq 20); do sleep 1; kill -0 -- "-$pg" 2>/dev/null || break; done
    if kill -0 -- "-$pg" 2>/dev/null; then kill -TERM -- "-$pg" 2>/dev/null; sleep 3; fi
    if kill -0 -- "-$pg" 2>/dev/null; then kill -KILL -- "-$pg" 2>/dev/null; fi
  fi
  rm -f "$DAY/$1.pid"
}
wait_log() { # wait_log NAME REGEX SECONDS -> 0 when the window's log matches
  local i
  for i in $(seq "$3"); do grep -aqE "$2" "$DAY/$1.log" 2>/dev/null && return 0; sleep 1; done
  return 1
}
run() {      # run NAME CMD...: run in this window, unbuffered; output also in a new DAY/logs/NAME_<time>.log (= $LOG)
  mkdir -p "$DAY/logs"
  LOG="$DAY/logs/$1_$(date +%H%M%S).log"; shift
  echo "\$ $*" | tee "$LOG"
  PYTHONUNBUFFERED=1 "$@" 2>&1 | tee -ia "$LOG"
  return "${PIPESTATUS[0]}"
}

# Ctrl-C stops the running command, not the wizard; the step then offers retry / skip / quit.
trap 'printf "\n（Ctrl-C：当前命令已停止）\n"' INT

menu() {     # menu "OPTIONS TEXT" ALLOWED_KEYS -> echo the key
  local r
  while true; do
    read -r -p "$(printf '\033[1m%s\033[0m ' "$1")" r || { echo q; return; }
    case " $2 " in *" $r "*) echo "$r"; return ;; esac
  done
}

driver_cmd() {
  if [ "$MOCK" = 1 ]; then echo "ros2 launch lbr_bringup mock.launch.py model:=iiwa7 ctrl:=lbr_joint_position_command_controller"
  else echo "ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7"; fi
}

lbrserver_text() {
  cat <<'EOF'
smartPAD 上：Applications → LBRServer，对话框依次选
    10（ms） → 192.168.10.11 → POSITION_CONTROL → POSITION，
然后按一次 Start（AUT 下按一次就行，不用一直按住）。
EOF
}

wait_robot() {   # -> 0 when FRI COMMANDING_ACTIVE; sets ROBOT_MODE
  local out
  out="$(python3 -u scripts/wizard_probe.py robot --timeout "${1:-900}" 2>&1 | grep --line-buffered -v UserWarning | tee /dev/stderr | grep -E '^(ROBOT|NO_ROBOT)' | tail -n 1)"
  case "$out" in
    ROBOT*) ROBOT_MODE="$(awk '{print $3}' <<< "$out")"; return 0 ;;
    *) return 1 ;;
  esac
}

controllers_ok() {   # joint position controller active (waits up to 30 s) and twist_controller not active
  # asks the controller manager's service directly, not 'ros2 control list_controllers': on 12-03 the ros2 CLI daemon
  # was left with an invalid context (every call failed with '!rclpy.ok()')
  local out
  out="$(python3 -u scripts/wizard_probe.py controllers --timeout 30 2>&1 | grep --line-buffered -v UserWarning | tee /dev/stderr | grep -E '^(CONTROLLERS_OK|TWIST_ACTIVE|JOINT_CTRL_INACTIVE|NO_CONTROLLER_MANAGER)' | tail -n 1)"
  case "$out" in
    CONTROLLERS_OK*) return 0 ;;
    TWIST_ACTIVE*) bad "Cartesian 控制器（twist_controller）还激活着：在笛卡尔窗口点 Back to joint position"; return 1 ;;
    NO_CONTROLLER_MANAGER*) bad "联系不上 controller_manager：驱动（窗口 R）在跑吗？"; return 1 ;;
    *) bad "关节位置控制器 30 s 内没激活：看窗口 R 有没有 'Configured and activated lbr_joint_position_command_controller'"
       echo "    窗口 R 里有 'LBR left COMMANDING_ACTIVE' 或 Current state 'IDLE' 的话：先重启驱动，再启动 LBRServer。"
       echo "    点动过的话：在笛卡尔窗口点 Back to joint position（窗口关了就重新打开再点）。"
       return 1 ;;
  esac
}

restart_driver() {   # after STOP / LBRServer stopped: the driver keeps sending an old state, so restart it first
  echo "重启驱动（停过 LBRServer 或按过 STOP 后，驱动必须先重启，再启动 LBRServer）..."
  stop_win R
  win R "R 驱动" 110x18+760+0 "$(driver_cmd)"
  if [ "$MOCK" = 0 ]; then
    wait_log R "Awaiting robot heartbeat" 40 || { bad "驱动没起来，看窗口 R"; return 1; }
    lbrserver_text
  else
    sleep 8; python3 tests/mock_prepare.py goto "$DAY" 2>&1 | grep -v UserWarning
  fi
  wait_robot 900
}

# ================================================================== steps
step0() {
  hdr 0 "准备检查（机器人和相机都不动）"
  echo "这次的文件都放在：$DAY"
  local problems=0
  if [ "$MOCK" = 1 ]; then
    ok "mock 演练：ROS 域 78，假机器人 + 假相机，跳过网络、防火墙、相机 USB 和安全清单"
    return 0
  fi
  if [ -n "${DOMAIN_BEFORE:-}" ]; then warn "这个终端原来设了 ROS_DOMAIN_ID=$DOMAIN_BEFORE，向导已经去掉（标定用默认域）"; else ok "没设 ROS_DOMAIN_ID（默认域）"; fi
  # programs that hold the camera or UDP 30200 (ours from an earlier start of the wizard are fine)
  local others
  others="$(pgrep -af 'record_bag\.py|realsense-viewer|realsense2_camera_node|sim_to_real_mirror|mirror_view|hardware\.launch\.py' | grep -v pgrep)"
  if alive C || alive R; then
    others="$(echo "$others" | grep -vE 'realsense2_camera_node|hardware\.launch\.py')"
    ok "上次向导开的相机/驱动窗口还在运行，接着用"
  fi
  if [ -n "$others" ]; then
    bad "这些程序在占用相机或机器人端口，先关掉它们（预览窗口按 q，镜像的 R/S/M 窗口 Ctrl-C 后关掉）："
    echo "$others" | sed 's/^/    /'; problems=1
  else ok "没有别的程序占用相机或机器人端口"; fi
  if ! alive R && ss -uln 2>/dev/null | grep -q ':30200 '; then
    bad "UDP 30200 已经被占用（另一个驱动在跑？镜像的三个窗口都要关）"; problems=1
  fi
  # camera
  local devs n
  devs="$(timeout 20 rs-enumerate-devices -s 2>&1 | grep -E 'Intel RealSense' | grep -v 'Device Name')"
  n="$(echo -n "$devs" | grep -c 'RealSense')"
  if alive C; then ok "相机节点已经在运行（窗口 C）"
  elif [ "$n" = 0 ]; then bad "没找到 RealSense：USB 线直接插笔记本的 USB 3 口（不经过扩展坞）"; problems=1
  elif [ "$n" -gt 1 ]; then bad "接了 $n 台 RealSense，只留标定用的那一台："; echo "$devs" | sed 's/^/    /'; problems=1
  else
    ok "相机：$(echo "$devs" | awk '{$1=$1; print}')"
    if ! grep -q "$SERIAL_EXPECTED" <<< "$devs"; then
      warn "不是 11-24 那台 D456（$SERIAL_EXPECTED）。标定照样做；第 2 步的相机检查对这台是第一次，必须做"
    fi
  fi
  # network
  if nmcli -t -f NAME con show --active 2>/dev/null | grep -qx 'kuka-fri'; then ok "网络 kuka-fri 已连接"
  else
    echo "连接机器人网络 kuka-fri ..."
    nmcli con up kuka-fri >/dev/null 2>&1 && ok "网络 kuka-fri 已连接" || warn "kuka-fri 连不上（扩展坞网线插好了吗？），先做相机的步骤，第 3 步前再试"
  fi
  if ping -c 2 -W 1 192.168.10.10 >/dev/null 2>&1; then ok "控制柜 192.168.10.10 ping 得通"
  else warn "控制柜 192.168.10.10 ping 不通（控制柜开机了吗？网线插在扩展坞上、另一头在 X66？）。相机步骤可以先做"; fi
  # firewall rule (needs root to read; ask instead)
  if [ -r /etc/ufw/user.rules ]; then
    if grep -q '30200' /etc/ufw/user.rules; then ok "防火墙规则已经有了（UDP 30200）"; else warn "防火墙里没有 UDP 30200 的规则"; fi
  elif [ "${S_UFW_OK:-}" = 1 ]; then ok "防火墙规则：之前确认过"
  elif yes_no "笔记本的防火墙规则（放行控制柜发来的 UDP 30200）以前加过吗？"; then st S_UFW_OK 1
  else
    echo "请你在另一个终端里自己运行这一条（要输入你的 sudo 密码）："
    echo "    sudo ufw allow in from 192.168.10.10 to any port 30200 proto udp"
    pause "运行完按回车"; st S_UFW_OK 1
  fi
  local free; free=$(df --output=avail -BG "$DAY" | tail -n 1 | tr -dc 0-9)
  [ "$free" -ge 5 ] && ok "磁盘还剩 ${free} GB" || { bad "磁盘只剩 ${free} GB"; problems=1; }
  [ "$problems" = 0 ] || return 1
  echo
  echo "安全和场景（每条确认一下）："
  local q
  for q in "操作单第一、二步做完了，相机三脚架/支架拧紧了；从现在起不再碰相机" \
           "smartPAD 钥匙开关在 AUT，急停就在手边，机械臂可达范围内没有人" \
           "托盘、器械、smartPAD、线缆都移出了机器人周围 30 cm（布和盖缝的板可以留着），地上的棋盘格拿走了" \
           "标定板的螺丝拧紧了，板是平的（放在桌上，边缘下面没有缝）"; do
    yes_no "  $q？" || { bad "先把这一条做好"; return 1; }
  done
  ok "准备完成"
}

step1() {
  hdr 1 "启动相机（窗口 C，机器人不动）"
  if [ "$MOCK" = 1 ]; then
    if ! alive R; then
      python3 tests/mock_prepare.py truth "$DAY" 2>&1 | grep -v UserWarning
      win R "R 驱动（mock）" 110x18+760+0 "$(driver_cmd)"
      sleep 8
      python3 tests/mock_prepare.py goto "$DAY" 2>&1 | grep -v UserWarning || { bad "mock 机器人没走到起始姿态"; return 1; }
      win S "S 假 FRI 状态（AUT）" 80x10+760+400 "python3 tests/fake_lbr_state.py --mode AUT"
    fi
    alive C || win C "C 假相机" 110x18+0+0 "python3 tests/fake_camera.py '$DAY/truth.json'"
  else
    if alive C; then ok "相机节点已经在运行"
    else win C "C 相机" 110x18+0+0 "scripts/camera.sh"; fi
    if ! wait_log C "RealSense Node Is Up" 40; then
      bad "相机节点 40 s 内没起来。窗口 C 的最后几行："; tail -n 8 "$DAY/C.log" | strip | sed 's/^/    /'
      echo "常见原因：别的程序占着相机（realsense-viewer、预览窗口）；USB 没插好。"
      stop_win C; return 1
    fi
    local usb name ser
    usb="$(grep -a 'Device USB type' "$DAY/C.log" | strip | tail -n 1 | sed 's/.*Device USB type: *//')"
    name="$(grep -a 'Device Name:' "$DAY/C.log" | strip | tail -n 1 | sed 's/.*Device Name: *//')"
    ser="$(grep -a 'Device Serial No' "$DAY/C.log" | strip | tail -n 1 | sed 's/.*Device Serial No: *//')"
    st S_CAM_NAME "$name"; st S_CAM_SERIAL "$ser"; st S_CAM_USB "$usb"
    echo "相机：$name，序列号 $ser，USB $usb"
    if [[ "$usb" == 2* ]]; then
      bad "相机接在 USB $usb 上：深度会断。拔下来插笔记本的 USB 3 口（SS 标记，常为蓝色），不经过扩展坞，然后选 r 重试"
      stop_win C; return 1
    fi
    ok "USB $usb"
  fi
  local out
  out="$(python3 -u scripts/wizard_probe.py camera --timeout 40 2>&1 | grep --line-buffered -v UserWarning | tee /dev/stderr | grep -E '^(CAMERA|NO_CAMERA)' | tail -n 1)"
  [[ "$out" == CAMERA* ]] || { bad "收不到彩色画面"; return 1; }
  ok "彩色画面 $(awk '{print $2", "$3" Hz"}' <<< "$out")"
}

step2() {
  hdr 2 "这台相机的检查（第一次必须做；机器人不动）"
  if [ -n "${S_CAMCHECK_DIR:-}" ] && [ "${S_CAMCHECK_SERIAL:-}" = "${S_CAM_SERIAL:-}" ]; then
    ok "今天已经检查过这台相机：${S_CAMCHECK_RESULT}（$S_CAMCHECK_DIR）"
    yes_no "要再检查一次吗？" || return 0
  fi
  echo "相机对着空桌面（桌面就是检查用的平面），机械臂不要在画面中间。"
  pause "好了按回车，开始检查（约 10 秒）"
  run camera_check python3 scripts/camera_check.py
  local rc=$? lg="$LOG"
  [ "$rc" = 0 ] || { bad "camera_check.py 出错（退出码 $rc）"; return 1; }
  st S_CAMCHECK_DIR "$(grep -a '^saved ' "$lg" | tail -n 1 | sed 's/^saved //')"
  st S_CAMCHECK_SERIAL "${S_CAM_SERIAL:-}"
  st S_CAMCHECK_RATES "$(grep -a '^colour ' "$lg" | tail -n 1 | cut -d';' -f1)"
  st S_CAMCHECK_DEPTH "$(grep -a '^depth centre' "$lg" | tail -n 1)"
  if grep -aq '^camera check: OK' "$lg"; then
    st S_CAMCHECK_RESULT "OK"; ok "相机检查 OK"
  else
    st S_CAMCHECK_RESULT "有警告"
    warn "相机检查有警告（上面每条后面写了处理办法）"
    if [[ "${S_CAM_NAME:-}" == *D435* ]]; then
      warn "这台是 D435：检查里 expected 噪声是按 D456（基线 95 mm）算的，D435 基线 50 mm，平面 RMS 大约是 expected 的 2 倍属正常"
    fi
    yes_no "警告处理过了 / 可以接受，继续？" || return 1
  fi
}

step3() {
  hdr 3 "机器人驱动和 LBRServer（窗口 R）"
  if [ "$MOCK" = 0 ]; then
    echo "控制柜上电，smartPAD 钥匙开关在 AUT。"
    if ! ping -c 2 -W 1 192.168.10.10 >/dev/null 2>&1; then
      nmcli con up kuka-fri >/dev/null 2>&1
      ping -c 2 -W 1 192.168.10.10 >/dev/null 2>&1 || { bad "控制柜 192.168.10.10 ping 不通：控制柜开机了吗？网线插在扩展坞上、另一头在 X66？"; return 1; }
    fi
    ok "控制柜 ping 得通"
    if alive R; then ok "驱动窗口 R 已经在运行"
    else
      if ss -uln 2>/dev/null | grep -q ':30200 '; then bad "UDP 30200 被占用：别的驱动（镜像的 R 窗口？）还在跑，关掉它"; return 1; fi
      win R "R 驱动" 110x18+760+0 "$(driver_cmd)"
      if ! wait_log R "Awaiting robot heartbeat|COMMANDING_ACTIVE" 40; then
        bad "驱动 40 s 内没起来。窗口 R 的最后几行："; tail -n 8 "$DAY/R.log" | strip | sed 's/^/    /'
        stop_win R; return 1
      fi
      ok "驱动在等控制柜的心跳（窗口 R 每秒一行 Awaiting robot heartbeat，正常）"
    fi
    echo; lbrserver_text; echo
  fi
  wait_robot 900 || return 1
  st S_ROBOT_MODE "$ROBOT_MODE"
  if [ "$ROBOT_MODE" = AUT ]; then ok "FRI COMMANDING_ACTIVE，模式 AUT"
  else
    warn "模式是 $ROBOT_MODE，不是 AUT。这套流程是按一个人、AUT 写的；T1 下要一直按住使能键和 Start"
    yes_no "确定用 $ROBOT_MODE 继续？" || return 1
  fi
}

step4() {
  hdr 4 "找起始姿态（窗口 D 看板，窗口 J 点动）"
  if [ "$MOCK" = 1 ]; then
    echo "mock：机器人已经在起始姿态（mock_prepare goto），跳过点动"
  else
    alive D || win D "D 看板（变绿 = 好的起始姿态）" 100x12+0+420 \
      "python3 scripts/board_view.py --board $BOARD --near $NEAR --far $FAR"
    alive J || win J "J 笛卡尔点动" 100x12+760+420 \
      "bash -c 'source ~/medrob_students/scripts/env.sh >/dev/null; unset ROS_DOMAIN_ID; exec ros2 run medrob_lab_demos cartesian_jog --domain 0'"
    cat <<EOF

在笛卡尔窗口（J）里：
  1. 信息栏应显示 FRI COMMANDING_ACTIVE、mode AUT、mirror not armed。
  2. 点 Switch to Cartesian，AUT 确认框点 Yes。从这一刻起，按住按钮机器人就会动（默认 5 mm/s、2°/s）。
  3. 先按住 +Rx 1-2 s 再松开：机器人慢慢转、一松开就停。A6 接近 0° 时再按住 +Rx 约 4 s，让 A6 离开 0°（腕部奇异）。
  4. 用 ±X/±Y/±Z 和 ±Rx/±Ry/±Rz 调到：
     - 法兰大致朝下、板面朝上，板在放器械的区域上方，离桌面约 25 cm（不低于 20 cm）；
     - 用 ±Rz（转 A7）让板朝远离机器人底座的方向伸出，手臂不挡板；
     - 板倾斜 10-20°（避开灯的反光）。
     需要大角度时速度可以调到 10°/s、20-40 mm/s。
  5. 看板窗口（D）边框变绿、显示 GOOD START POSE：24 个角点全看到，距离 ${NEAR}-${FAR} m（最好 0.42-0.55 m），视角 < 30°，板不贴边。
     相机这次重新对准过：板完整在画面里、24 个角点都在才行。
  6. 在笛卡尔窗口点 Back to joint position（提示 the joints moved 0.0x° at the switch）。
EOF
    pause "变绿并点了 Back to joint position 之后按回车（我来检查）"
  fi
  echo "检查控制器："
  controllers_ok || return 1
  ok "关节位置控制器激活，Cartesian 控制器没激活"
  echo "检查起始姿态（看 4 秒）："
  local lg="$DAY/board_check.log"
  python3 -u scripts/board_view.py --board "$BOARD" --near "$NEAR" --far "$FAR" --seconds 4 --no-window 2>&1 \
    | grep -v UserWarning > "$lg"
  grep -E '^(GOOD START POSE|adjust)' "$lg" | tail -n 2 | sed 's/^/    /'
  if grep -E '^(GOOD START POSE|adjust)' "$lg" | tail -n 2 | grep -q "GOOD START POSE"; then ok "起始姿态好"
  else bad "还不是好的起始姿态（上面写了要怎么调）"; return 1; fi
  if [ "$MOCK" = 0 ]; then
    stop_win D; stop_win J
    ok "关掉了看板和点动窗口"
  fi
}

step5() {
  hdr 5 "规划采集姿态（只算，不动）"
  run collect_dryrun python3 scripts/handeye_collect.py --board "$BOARD" --aut --dry-run --no-window "${VISARG[@]}"
  local rc=$? lg="$LOG"
  if grep -aq "board not usable at the start pose" "$lg"; then bad "起始姿态下板不能用：回第 4 步"; NEXT=4; return 0; fi
  [ "$rc" = 0 ] || { bad "规划出错（退出码 $rc）"; return 1; }
  local sp np low dist
  sp="$(grep -a '^start pose:' "$lg" | tail -n 1)"
  np="$(grep -aoE '^[0-9]+ poses \([0-9]+ rejected' "$lg" | tail -n 1)"
  low="$(grep -aoE 'lowest flange height [-+0-9.]+ cm' "$lg" | tail -n 1 | grep -oE '[-+0-9.]+')"
  dist="$(grep -oE 'board [0-9.]+ m' <<< "$sp" | grep -oE '[0-9.]+')"
  np="$(awk '{gsub(/\(/,""); print $1" 个姿态（规划器拒绝 "$3" 个）"}' <<< "$np")"
  st S_START "$sp"; st S_PLAN "$np"; st S_LOWEST_CM "$low"
  echo; echo "  起始姿态：${sp#start pose: }"; echo "  计划：$np"; echo "  法兰最低点相对起点：${low} cm（最多 -8 cm）"
  if [ -n "$dist" ] && awk -v d="$dist" 'BEGIN{exit !(d < 0.42)}'; then
    warn "板离相机只有 $dist m：小于 0.42 m 时深度检查可能缺数据（只影响深度偏差那一项）"
  fi
  ok "规划没问题"
}

step6() {
  hdr 6 "采集（机器人会自己动，约 2 分钟）"
  echo "机器人依次走约 16 个姿态（倾斜 15-20°、绕法线转最多 45°、平移 4-8 cm），每个停 1 s 取 5 帧，最后回到起始姿态。"
  echo "每行正常是：24 corners，PnP rms 0.05-0.2 px，jitter < 0.1 px。个别姿态被挡跳过不要紧，至少要 10 个。"
  move_banner
  local args=(--board "$BOARD" --aut "${VISARG[@]}")
  [ "$NOWIN" = 1 ] && args+=(--no-window)
  if [ -n "${RESUME_DIR:-}" ]; then
    local rargs=(--resume "$RESUME_DIR" --aut); [ "$NOWIN" = 1 ] && rargs+=(--no-window)
    run collect python3 scripts/handeye_collect.py "${rargs[@]}"
  else
    run collect python3 scripts/handeye_collect.py "${args[@]}"
  fi
  local lg="$LOG" line dir n m
  line="$(grep -aE '^samples in .*: [0-9]+ of [0-9]+ poses' "$lg" | tail -n 1)"
  if [ -z "$line" ]; then
    if grep -aq "^not started" "$lg"; then warn "没有开始（没输入 y）"; else bad "采集没有正常结束（看上面的输出）"; fi
    return 1
  fi
  dir="$(sed -E 's/^samples in (.*): [0-9]+ of [0-9]+ poses/\1/' <<< "$line")"
  n="$(grep -oE '[0-9]+ of [0-9]+ poses' <<< "$line" | awk '{print $1}')"
  m="$(grep -oE '[0-9]+ of [0-9]+ poses' <<< "$line" | awk '{print $3}')"
  st S_COLLECTION "$dir"; st S_COLLECTED "$n/$m"
  RESUME_DIR=""
  if tail -n 4 "$lg" | grep -aq "^STOPPED"; then
    bad "采集中途停了：$(grep -a '^STOPPED' "$lg" | tail -n 1)"
    echo "已经采到 $n 个，文件夹 $dir"
    case "$(menu "c = 接着采（我先重启驱动，你再启动 LBRServer）  4 = 回第 4 步  q = 退出：" "c 4 q")" in
      c) restart_driver || return 1; RESUME_DIR="$dir"; NEXT=6; return 0 ;;
      4) NEXT=4; return 0 ;;
      *) QUIT=1; return 0 ;;
    esac
  fi
  if [ "$n" -lt 10 ]; then
    bad "只采到 $n 个（至少 10 个）：板常被手臂挡住。回第 4 步，转 A7 让板朝外伸"; NEXT=4; return 0
  fi
  ok "采到 $n / $m 个姿态"
}

step7() {
  hdr 7 "求解（机器人不动）"
  [ -n "${S_COLLECTION:-}" ] || { bad "还没有采集数据（第 6 步）"; NEXT=6; return 0; }
  run solve python3 scripts/handeye_solve.py "$S_COLLECTION"
  local rc=$? lg="$LOG"
  [ "$rc" = 0 ] || { bad "求解出错（退出码 $rc）"; return 1; }
  local verdict sol
  verdict="$(grep -aoE '^verdict: [A-Z_]+' "$lg" | tail -n 1 | awk '{print $2}')"
  sol="$(grep -a '^saved ' "$lg" | tail -n 1 | sed 's/^saved //')"
  st S_VERDICT "$verdict"; st S_SOLVE "$sol"
  st S_SAMPLES_USED "$(grep -aoE '^samples used [0-9/]+' "$lg" | tail -n 1 | awk '{print $3}')"
  st S_PIX_RMS "$(grep -aoE '^pixel RMS [0-9.]+ px' "$lg" | tail -n 1 | awk '{print $3}')"
  st S_SIGMA "$(grep -aoE 'camera 1-sigma \[[^]]*\] mm' "$lg" | tail -n 1 | sed 's/camera 1-sigma //')"
  st S_SPAN "$(grep -aoE '^flange orientations span [0-9.]+ deg' "$lg" | tail -n 1 | awk '{print $4}')"
  st S_LOO "$(grep -aoE 'board centre error median [0-9.]+ mm, max [0-9.]+ mm' "$lg" | tail -n 1 | sed 's/board centre error //')"
  st S_DEPTH_BIAS "$(grep -a 'depth on the board' "$lg" | tail -n 1 | sed 's/.*median bias //')"
  st S_CAMPOSE "$(grep -a 'in lbr_link_0:' "$lg" | tail -n 1 | sed 's/.*in lbr_link_0: //')"
  echo
  echo "  对照合格线：verdict GOOD；samples used ≥ 10；pixel RMS ≤ 0.6 px；留一法中位 ≤ 2.5 mm、最大 ≤ 6 mm；"
  echo "              1-sigma 每轴 ≤ 1.5 mm；flange orientations span ≥ 25°；深度偏差几毫米以内（只报告）"
  if [ "$verdict" != GOOD ]; then
    bad "判定 $verdict，不能装。对照原因："
    cat <<'EOF'
    可用姿态太少      → 板常被手臂挡住：转 A7 让板朝外伸，回第 4 步
    留一法误差大      → 板松动或相机被碰过：拧紧、确认相机没动，回第 4 步
    像素 RMS 大       → 反光、模糊或板翘曲：调整倾斜角避开灯光，检查板是否平
    转动范围太小      → 起始姿态离关节限位太近：换一个更舒展的起始姿态
    像素 RMS 大，深度偏差也大（> 8 mm）→ 格子边长不对（12-03：按 21.0 mm 是 0.62 px、+14 mm，实际 21.45 mm）
EOF
    if grep -aq '^hint:' "$lg"; then
      echo "  求解提示格子边长可能不对。扫一遍边长（只算，不动，几秒钟）："
      python3 scripts/square_scan.py "$S_COLLECTION" 2>&1 | grep -v UserWarning | sed 's/^/    /'
      echo "  用尺子量 7 格那条边确认后，手动重新求解：python3 scripts/handeye_solve.py $S_COLLECTION --square-mm <边长>"
      echo "  以后采集前把边长写进 $BOARD（square_m，单位米）。"
    fi
    case "$(menu "4 = 回第 4 步重来  q = 退出（结果保留）：" "4 q")" in
      4) NEXT=4 ;; *) QUIT=1 ;;
    esac
    return 0
  fi
  ok "判定 GOOD"
  if [ "$MOCK" = 1 ]; then
    st S_CALIB "$sol/handeye.json"; ok "mock：不装进 config/，验证直接用 $S_CALIB"
  elif yes_no "装成当前标定 config/handeye_current.json？"; then
    run solve_install python3 scripts/handeye_solve.py "$S_COLLECTION" --install || { bad "安装出错"; return 1; }
    st S_CALIB "$C/config/handeye_current.json"; st S_INSTALLED "$(grep -a '^installed as ' "$LOG" | tail -n 1 | sed 's/^installed as //')"
    st S_SOLVE "$(grep -a '^saved ' "$LOG" | tail -n 1 | sed 's/^saved //')"     # the solve that was installed
    ok "已安装：$S_CALIB"
  else
    st S_CALIB "$sol/handeye.json"; warn "没安装；验证用 $S_CALIB"
  fi
  show_result "$S_SOLVE"
}

show_result() {   # show_result SOLVE_DIR: the 4x4 transforms into DAY, record sheet, open the folder
  local f="$DAY/相机-基座齐次变换_T_base_camera_$(date +%H%M%S).txt"
  echo
  python3 scripts/wizard_result.py "$1/handeye.json" "$f" 2>&1 | grep -v UserWarning
  [ -s "$f" ] || { warn "没写出结果文件（看上面的输出）"; return 0; }
  st S_RESULT_TXT "$f"
  write_record
  ok "相机-基座齐次变换：$f"
  if [ "$NOWIN" = 0 ]; then
    ( xdg-open "$DAY" >/dev/null 2>&1 & )
    ok "已经打开结果文件夹（记录表在验证和收尾后自动更新）"
  fi
}

step8() {
  hdr 8 "验证：6 个没参与标定的新姿态（机器人会动，约 1 分钟）"
  [ -n "${S_CALIB:-}" ] || { bad "还没有标定结果（第 7 步）"; NEXT=7; return 0; }
  move_banner
  local extra=()
  [ "$NOWIN" = 1 ] && extra+=(--no-window)
  run verify python3 scripts/handeye_verify.py --move --aut --calib "$S_CALIB" "${extra[@]}" "${VVISARG[@]}"
  local lg="$LOG" line med mx
  line="$(grep -aE '^held-out: board centre median' "$lg" | tail -n 1)"
  if [ -z "$line" ]; then
    bad "验证没有正常结束（看上面的输出）"
    if grep -aqE "^STOPPED|robot not in COMMANDING_ACTIVE|need camera frames" "$lg" && yes_no "机器人停过：先重启驱动（之后你在 smartPAD 上重新启动 LBRServer）？"; then
      restart_driver
    fi
    return 1
  fi
  med="$(grep -oE 'median [0-9.]+' <<< "$line" | awk '{print $2}')"
  mx="$(grep -oE 'max [0-9.]+' <<< "$line" | awk '{print $2}')"
  st S_VERIFY "中位 $med mm，最大 $mx mm"
  st S_VERIFY_DIR "$(grep -a '^saved ' "$lg" | tail -n 1 | sed 's/^saved //')"
  if awk -v a="$med" -v b="$mx" 'BEGIN{exit !(a <= 3 && b <= 6)}'; then
    st S_VERIFY_PASS 1; write_record; ok "验证合格：板中心误差中位 $med mm（≤ 3）、最大 $mx mm（≤ 6）"
  else
    st S_VERIFY_PASS 0; write_record; bad "验证不合格：中位 $med mm、最大 $mx mm（要 ≤ 3 / ≤ 6）"
    echo "常见原因：板松动、相机被碰过、起始姿态的视角太单一。"
    case "$(menu "4 = 回第 4 步重新标定  c = 记下结果继续收尾  q = 退出：" "4 c q")" in
      4) NEXT=4 ;; c) ;; *) QUIT=1 ;;
    esac
    return 0
  fi
  if [ "$NOWIN" = 0 ] && yes_no "要看一眼实时叠加吗（机器人不动；黄色骨架、红色预测的板应和图像对齐；按 q 退出）？"; then
    run verify_live python3 scripts/handeye_verify.py --calib "$S_CALIB"
  fi
}

step9() {
  hdr 9 "用器械做一次独立检查（可选；机器人不动）"
  [ "$MOCK" = 1 ] && { echo "mock：跳过"; return 0; }
  yes_no "现在做吗？（需要一件器械和尺子，约 5 分钟）" || { st S_PROBE "没做"; return 0; }
  cat <<'EOF'
  1. 把一件器械平放在绿布上，在相机画面里、机械臂够不到的地方。
  2. 窗口里依次点器械的两端：程序给出两点距离和基座坐标。尖端测不到深度（no depth here）时，点在紧挨尖端的布上。
     距离和尺子量的应差 2-3 mm 以内；z 应接近桌面高度（接近 0）。换个位置再放一次。按 q 退出。
EOF
  pause "放好了按回车"
  run probe python3 scripts/instrument_probe.py --calib "$S_CALIB"
  local d r
  d="$(grep -aoE 'distance P[0-9]+-P[0-9]+: [0-9.]+ mm' "$LOG" | tail -n 1 | grep -oE '[0-9.]+ mm')"
  ask r "尺子量的长度是多少 mm？（回车跳过）"
  st S_PROBE "程序 ${d:-?} / 尺子 ${r:-?} mm"
}

step10() {
  hdr 10 "收尾：录制姿态、关驱动和相机"
  if [ "$MOCK" = 0 ]; then
    cat <<'EOF'
机器人现在停在起始姿态（板还在法兰上）。操作单第三步的 7 段录制里，机器人要保持一个固定姿态不动。
  - 就用现在这个姿态：直接按回车；
  - 要换姿态：AUT 下 smartPAD 不能点动，选 j 打开笛卡尔窗口移过去，移好后点 Back to joint position 再关掉窗口。
EOF
    if [ "$(menu "回车 = 就用现在的姿态   j = 打开笛卡尔窗口：" " j")" = j ]; then
      win J "J 笛卡尔点动" 100x12+760+420 \
        "bash -c 'source ~/medrob_students/scripts/env.sh >/dev/null; unset ROS_DOMAIN_ID; exec ros2 run medrob_lab_demos cartesian_jog --domain 0'"
      pause "移好、点了 Back to joint position 之后按回车"
      stop_win J
    fi
  fi
  local js; js="$(python3 -u scripts/wizard_probe.py joints 2>&1 | grep '^JOINTS' | sed 's/^JOINTS //')"
  st S_REC_JOINTS "$js"
  echo "录制姿态的关节角（度，A1-A7）：$js"
  [ "$MOCK" = 0 ] && echo "也用手机拍一张 smartPAD 上关节角的照片。"
  if [ "$MOCK" = 0 ]; then
    pause "smartPAD 上停止 LBRServer，然后按回车（我来关驱动和相机）"
  fi
  stop_win R; stop_win S; stop_win C; stop_win D; stop_win J
  sleep 1
  if pgrep -f 'realsense2_camera_node' >/dev/null && [ "$MOCK" = 0 ]; then
    bad "还有一个相机节点在运行（不是向导开的？）："; pgrep -af 'realsense2_camera_node' | sed 's/^/    /'; return 1
  fi
  if [ "$MOCK" = 0 ] && ss -uln 2>/dev/null | grep -q ':30200 '; then warn "UDP 30200 还被占着：还有驱动在跑"; fi
  ok "驱动和相机节点都关了；相机已经释放，可以做操作单第三步（rec_set.sh）"
  if [ "$MOCK" = 0 ]; then
    cat <<'EOF'
  还要做：
  - 三脚架脚下贴胶带做标记，拍一张整体照片；
  - 托盘和器械按正式实验摆回去；
  - 从现在起不再碰相机（之后的真机实验都用今天的标定）。
EOF
  fi
}

write_record() {  # (re)write the record sheet from the state file; called after steps 7, 8 and 11
  [ -f "$STATE" ] && source "$STATE"
  local f="$DAY/记录表_手眼标定_$(date +%Y%m%d).md" pass="不合格"
  [ "${S_VERDICT:-}" = GOOD ] && [ "${S_VERIFY_PASS:-0}" = 1 ] && pass="合格"
  [ "${S_VERDICT:-}" = GOOD ] && [ -z "${S_VERIFY_PASS:-}" ] && pass="求解 GOOD，还没验证"
  cat > "$f" <<EOF
# 手眼标定记录（$(date '+%Y-%m-%d %H:%M')$([ "$MOCK" = 1 ] && echo '，mock 演练'）)

结论：**$pass**（求解判定 ${S_VERDICT:-?}；新姿态验证 ${S_VERIFY:-还没做}；合格线：GOOD，中位 ≤ 3 mm、最大 ≤ 6 mm）

相机-基座齐次变换（4×4）：${S_RESULT_TXT:-还没有}

| 项 | 数值 |
| --- | --- |
| 相机 / 序列号 / USB | ${S_CAM_NAME:-?} / ${S_CAM_SERIAL:-?} / ${S_CAM_USB:-?} |
| 相机检查 | ${S_CAMCHECK_RESULT:-没做}；${S_CAMCHECK_RATES:-}；${S_CAMCHECK_DEPTH:-} |
| 机器人模式 | ${S_ROBOT_MODE:-?} |
| 起始姿态 | ${S_START:-?} |
| 计划 / 实际采到 | ${S_PLAN:-?} / ${S_COLLECTED:-?}；法兰最低点相对起点 ${S_LOWEST_CM:-?} cm |
| samples used | ${S_SAMPLES_USED:-?} |
| pixel RMS | ${S_PIX_RMS:-?} px |
| 留一法板中心误差 | ${S_LOO:-?} |
| camera 1-sigma | ${S_SIGMA:-?} |
| flange orientations span | ${S_SPAN:-?}° |
| 深度偏差 | ${S_DEPTH_BIAS:-?} |
| 相机在 lbr_link_0 下 | ${S_CAMPOSE:-?} |
| 验证：板中心误差 | ${S_VERIFY:-?} |
| 器械长度检查 | ${S_PROBE:-没做} |
| 录制姿态关节角（°，A1-A7） | ${S_REC_JOINTS:-?} |
| 采集文件夹 | ${S_COLLECTION:-?} |
| 求解文件夹 | ${S_SOLVE:-?} |
| 用的标定文件 | ${S_CALIB:-?} |
| 验证文件夹 | ${S_VERIFY_DIR:-?} |
| 相机检查文件夹 | ${S_CAMCHECK_DIR:-?} |

图片和日志只留在本机（画面里可能有人）。
EOF
  if [ -s "${S_RESULT_TXT:-}" ]; then
    { printf '\n## 相机-基座齐次变换\n\n```text\n'; cat "$S_RESULT_TXT"; printf '```\n'; } >> "$f"
  fi
  st S_RECORD "$f"
}

step11() {
  hdr 11 "记录表"
  write_record
  ok "记录表：$S_RECORD"
  [ -n "${S_RESULT_TXT:-}" ] && ok "相机-基座齐次变换：$S_RESULT_TXT"
}

# ================================================================== main loop
NAMES=("准备检查" "相机" "相机检查" "驱动和 LBRServer" "起始姿态" "规划" "采集" "求解" "验证" "器械检查" "收尾" "记录表")
mock_cleanup() { trap '' INT HUP TERM; for w in C S D J R; do stop_win "$w"; done; }
[ "$MOCK" = 1 ] && trap 'mock_cleanup' EXIT

printf '\033[1m手眼标定向导%s：%s\033[0m\n' "$([ "$MOCK" = 1 ] && echo '（mock 演练）')" "$(date '+%F %T')"
echo "步骤：$(for i in "${!NAMES[@]}"; do printf '%s %s  ' "$i" "${NAMES[$i]}"; done)"
echo "每一步不行时可以重试；中途退出后用  bash handeye_oneclick.sh --from <步号>  接着做（之前的结果都保留）。"
i="$FROM"; QUIT=0; RESUME_DIR=""
while [ "$i" -le 11 ] && [ "$QUIT" = 0 ]; do
  NEXT=$((i + 1))
  if "step$i"; then
    st S_LAST_DONE "$i"
    i="$NEXT"
  else
    case "$(menu "第 $i 步没过：r = 重试  s = 跳过这一步  q = 退出（窗口 C/R 留着，之后 --from $i 接着做）：" "r s q")" in
      r) ;;
      s) i=$((i + 1)) ;;
      *) QUIT=1 ;;
    esac
  fi
done
if [ "$QUIT" = 1 ]; then
  echo "退出了。接着做：bash $C/handeye_oneclick.sh --from $i"
  [ "$MOCK" = 0 ] && echo "（相机和驱动窗口还开着；不再继续的话：smartPAD 停 LBRServer，窗口 R、C 里 Ctrl-C）"
else
  printf '\033[1;32m全部做完。记录表：%s\033[0m\n' "${S_RECORD:-}"
fi
