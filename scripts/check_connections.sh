#!/usr/bin/env bash
# Collegamenti fisici (camera USB, KUKA Ethernet/FRI) PRIMA dei controlli ROS 2. Non muove nulla, non serve ROS.
# Meglio nella WSL (vede anche Windows); funziona anche nel container e sul PC Ubuntu del laboratorio.
#   bash scripts/check_connections.sh [all|camera|robot|fri-listen] [--probe] [--seconds 30]   (docs/guida/README.md)
cd "$(dirname -- "${BASH_SOURCE[0]}")/.." && exec python3 scripts/check_connections.py "$@"
