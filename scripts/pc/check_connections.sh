#!/usr/bin/env bash
# Collegamenti fisici (camera USB, KUKA Ethernet/FRI) PRIMA dei controlli ROS 2. Non muove nulla, non serve ROS.
# Sul PC con Ubuntu (o nel container, che usa la rete del PC).
#   bash scripts/pc/check_connections.sh [all|camera|robot|fri-listen] [--probe] [--seconds 30]   (docs/guida/README.md)
cd "$(dirname -- "${BASH_SOURCE[0]}")/../.." && exec python3 scripts/pc/check_connections.py "$@"
