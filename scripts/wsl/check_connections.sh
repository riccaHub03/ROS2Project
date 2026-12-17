#!/usr/bin/env bash
# Collegamenti fisici (camera USB, KUKA Ethernet/FRI) PRIMA dei controlli ROS 2. Non muove nulla, non serve ROS.
# Nella WSL (vede anche Windows); nel container i controlli lato Windows vengono saltati.
#   bash scripts/wsl/check_connections.sh [all|camera|robot|fri-listen] [--probe] [--seconds 30]   (docs/guida/README.md)
cd "$(dirname -- "${BASH_SOURCE[0]}")/../.." && exec python3 scripts/wsl/check_connections.py "$@"
