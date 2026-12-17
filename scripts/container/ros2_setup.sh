#!/usr/bin/env bash
# Prepara il workspace ROS 2 del robot REALE nel container: lbr-stack con FRI 1.16 in ROS2_workspace/ + il kit medrob_iiwa_kit.
#   bash scripts/container/ros2_setup.sh              (dentro il container; 10-20 minuti la prima volta, e' ripetibile)
#   JOBS=2 bash scripts/container/ros2_setup.sh       (meno compilazioni in parallelo)
#   SKIP_ROSDEP=1 bash scripts/container/ros2_setup.sh
# Un workspace gia' compilato con FRI 1.15 viene riportato a 1.16 (stesse cartelle, fri al ramo 1.16, ricompilazione).
# Poi, in ogni terminale per il robot:  source scripts/container/robot_env.sh
set -eo pipefail
P="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
KIT="$P/third_party/medrob_iiwa_kit"
WS="$P/ROS2_workspace"
JOBS="${JOBS:-4}"
SKIP_KEYS="gz_ros2_control ros_gz_sim ros_gz_bridge moveit_planners moveit_planners_chomp moveit_setup_assistant"
step() { printf '\n==== %s\n' "$*"; }

step "0/5 controlli"
[ -f /opt/ros/humble/setup.bash ] || { echo "ROS 2 Humble non trovato: lancia questo script dentro il container (bash scripts/wsl/docker_shell.sh)"; exit 1; }
[ -d "$KIT/ros2_ws" ] || { echo "manca $KIT: il subtree del kit non e' stato importato"; exit 1; }
# ambiente pulito: solo Humble, poi il workspace appena compilato
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
for tool in vcs colcon rosdep git; do command -v "$tool" >/dev/null || { echo "manca $tool"; exit 1; }; done
/usr/bin/python3 -c "import pybullet, numpy, yaml; from PyQt5 import QtWidgets" || { echo "mancano moduli Python (pybullet, numpy, PyYAML, PyQt5)"; exit 1; }

step "1/5 lbr-stack FRI 1.16 -> $WS/src"
mkdir -p "$WS/src"
# Cloni espliciti (stesse revisioni di ros2/workspace.repos). Niente `vcs import`: se il progetto e' un git worktree il suo .git
# punta a un percorso dell'host e vcs fallisce dentro il container; qui git gira da / e ogni clone ha il proprio .git.
/usr/bin/python3 - "$P/ros2/workspace.repos" <<'PY' | while read -r name url version; do
import sys, yaml
for name, repo in yaml.safe_load(open(sys.argv[1]))["repositories"].items():
    print(name, repo["url"], repo["version"])
PY
  dest="$WS/src/$name"
  # safe.directory: nel container git gira come root, ma i repository clonati dalla WSL sono dell'utente (dubious ownership)
  g() { git -c "safe.directory=$dest" -c advice.detachedHead=false -C "$dest" "$@"; }
  [ -d "$dest/.git" ] || git -C / clone --quiet "$url" "$dest"
  g fetch --quiet --tags origin
  g checkout --quiet "$version"
  echo "  $name at $(g describe --tags --always)"
done
SYS_CFG="$WS/src/lbr_fri_ros2_stack/lbr_description/ros2_control/lbr_system_config.yaml"
# Il file nel tag dichiara FRI 1.15: il controller del laboratorio e' 1.16 (stessa modifica di third_party/medrob_iiwa_kit/scripts/install.sh)
sed -i 's/^\(    minor_version:\) 15$/\1 16/' "$SYS_CFG"
grep -q "^    minor_version: 16$" "$SYS_CFG" || { echo "impossibile impostare FRI 1.16 in $SYS_CFG"; exit 1; }
echo "  FRI client SDK 1.16, porta 30200"

step "2/5 dipendenze (rosdep)"
if [ -z "${SKIP_ROSDEP:-}" ]; then
  [ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init
  rosdep update >/dev/null 2>&1 || echo "  (rosdep update non riuscito: uso la cache)"
  rosdep install --from-paths "$WS/src" --ignore-src -r -y --skip-keys "$SKIP_KEYS" 2>&1 | tail -4 || true
fi

step "3/5 compilazione lbr-stack (solo lbr_bringup e le sue dipendenze)"
cd "$WS"
MAKEFLAGS="-j$JOBS" colcon build --symlink-install --parallel-workers "$JOBS" --packages-up-to lbr_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | grep -E "^(Starting|Finished|Failed|Summary)|ERROR|error:" || true
[ -f "$WS/install/lbr_bringup/share/lbr_bringup/package.xml" ] || { echo "compilazione fallita: vedi $WS/log/latest_build"; exit 1; }

step "4/5 kit (pacchetto medrob_lab_demos + twin PyBullet)"
source "$WS/install/setup.bash"
( cd "$KIT/ros2_ws" && colcon build --symlink-install 2>&1 | tail -3 )
( cd "$KIT/lbr_pybullet_ros" && bash scripts/setup.sh 2>&1 | tail -3 )

step "5/5 file del modello con i percorsi di questo container"
LBR_WS="$WS" source "$KIT/scripts/env.sh"
/usr/bin/python3 "$KIT/scripts/configure_assets.py"
cat <<MSG

Pronto. In ogni terminale per il robot:   source $P/scripts/container/robot_env.sh
Prova senza robot (hardware finto):       bash $KIT/scripts/test_twin_program_mock.sh
Controlli: python3 -m pipeline.real.checks all   (rete, driver, camera, calibrazione, servizi)
MSG
