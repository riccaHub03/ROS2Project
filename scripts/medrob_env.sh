# Da caricare in OGNI terminale che parla con il robot reale (dentro il container):   source scripts/medrob_env.sh
# Carica ROS 2 Humble + lbr-stack FRI 1.16 (ROS2_workspace_real) + il kit medrob_iiwa_kit + la libreria `pipeline` del progetto.
# Parte da un ambiente pulito: ROS2_workspace (FRI 1.15, simulazione) NON deve restare nel path insieme a questo.
_P="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export LBR_WS="${LBR_WS:-$_P/ROS2_workspace_real}"
source "$_P/third_party/medrob_iiwa_kit/scripts/env.sh"      # Humble + lbr-stack (LBR_WS) + kit + profilo DDS locale
export PYTHONPATH="$_P${PYTHONPATH:+:$PYTHONPATH}"             # `import pipeline` dai nodi e dagli script
# Dominio ROS del driver reale: ogni programma del kit deve stare nello stesso dominio (30 = driver, 87 = twin)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
echo "[medrob_env] robot reale: LBR_WS=$LBR_WS  ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
unset _P
