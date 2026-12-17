# Da caricare in OGNI terminale della pipeline reale (dentro il container):   source scripts/container/robot_env.sh
# Carica ROS 2 Humble + lbr-stack FRI 1.16 (ROS2_workspace) + il kit medrob_iiwa_kit + la libreria `pipeline` del progetto, e il dominio
# ROS 30: driver del robot, camera e pipeline devono stare nello STESSO dominio (la pipeline legge camera e TF della flangia insieme).
_P="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export LBR_WS="${LBR_WS:-$_P/ROS2_workspace}"
source "$_P/third_party/medrob_iiwa_kit/scripts/env.sh"      # Humble + lbr-stack (LBR_WS) + kit + profilo DDS locale
export PYTHONPATH="$_P${PYTHONPATH:+:$PYTHONPATH}"             # `import pipeline` dai nodi e dagli script
# Dominio ROS del driver reale: ogni programma del kit deve stare nello stesso dominio (30 = driver, 87 = twin)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
echo "[robot_env] robot reale: LBR_WS=$LBR_WS  ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
# Memoria condivisa per DDS: il profilo del kit riserva 16 MB di /dev/shm per ogni processo ROS. Nel /dev/shm da 64 MB di un
# container creato senza --ipc host il driver perde i suoi controller (spawner morti dopo 30 s, niente /lbr/joint_states).
# I programmi interrotti con Ctrl-C lasciano segmenti orfani: `fastdds shm clean` toglie solo quelli dei processi finiti.
command -v fastdds >/dev/null && fastdds shm clean >/dev/null 2>&1
_shm_mb="$(df -Pm /dev/shm 2>/dev/null | awk 'NR==2 {print $2}')"
if [ -n "$_shm_mb" ] && [ "$_shm_mb" -lt 256 ]; then
  echo "[robot_env] ATTENZIONE: /dev/shm e' di ${_shm_mb} MB: il container e' stato creato senza --ipc host e i nodi ROS" \
       "non riusciranno a parlarsi. Ricrealo con: bash scripts/wsl/docker_shell.sh (docs/installazione.md)" >&2
fi
unset _shm_mb
unset _P
