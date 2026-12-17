#!/usr/bin/env bash
# Apre in tmux (dentro il container) i tre processi del mirror come fa third_party/medrob_iiwa_kit/scripts/open_mirror_windows.sh con
# gnome-terminal, che nel container non c'e': R = driver lbr-stack (dominio 30), S = finestra del mirror + twin PyBullet (dominio 87),
# M = nodo sim_to_real_mirror. Le finestre grafiche (Qt) escono sullo schermo del PC (X11). Poi avvia LBRServer sulla smartPAD (docs/robot-reale-fri.md).
#   bash scripts/container/robot_tmux.sh           # crea la sessione "medrob" e si attacca; Ctrl-b d per staccarsi, `tmux kill-session -t medrob` per fermare tutto
set -eo pipefail
P="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
KIT="$P/third_party/medrob_iiwa_kit"
command -v tmux >/dev/null || { echo "tmux non trovato (e' nel Dockerfile: ricostruisci l'immagine o apt install tmux)"; exit 1; }
if ss -ulpn 2>/dev/null | grep -q ":30200 "; then echo "UDP 30200 gia' in uso: c'e' gia' un driver. Fermalo prima."; exit 1; fi
if ! ip -4 -o addr show 2>/dev/null | grep -q " 192\.168\.10\.11/"; then
  echo "NOTA: nessuna interfaccia ha 192.168.10.11: il robot non raggiunge questo computer (python3 -m pipeline.real.checks robot)."
  echo "      Avvio comunque: il twin e la finestra funzionano anche senza robot."
fi
L="$P/logs/medrob_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$L"
ENVSRC="source '$P/scripts/container/robot_env.sh' >/dev/null"
tmux kill-session -t medrob 2>/dev/null || true
tmux new-session -d -s medrob -n R_driver "bash -lc \"$ENVSRC; export ROS_DOMAIN_ID=30; ros2 launch lbr_bringup hardware.launch.py ctrl:=lbr_joint_position_command_controller model:=iiwa7 2>&1 | tee '$L/R_driver.log'; bash\""
sleep 7
tmux new-window -t medrob -n S_view "bash -lc \"$ENVSRC; ros2 run medrob_lab_demos mirror_view --start-twin 2>&1 | tee '$L/S_view.log'; bash\""
sleep 12
tmux new-window -t medrob -n M_mirror "bash -lc \"$ENVSRC; ros2 run medrob_lab_demos sim_to_real_mirror --sim-domain 87 --robot-domain 30 --ros-args --params-file '$KIT/ros2_ws/src/medrob_lab_demos/config/mirror_safe.yaml' 2>&1 | tee '$L/M_mirror.log'; bash\""
echo "R: driver, S: finestra+twin, M: mirror. Log in $L. Ora avvia LBRServer sulla smartPAD."
exec tmux attach -t medrob
