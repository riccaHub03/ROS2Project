#!/usr/bin/env bash
# Controllo "all" prima di una sessione con l'attrezzatura reale (non muove nulla). Dentro il container, dopo source scripts/robot_env.sh.
#   bash scripts/container/check_all.sh [opzioni di: python3 -m pipeline.real.checks --help]
cd "$(dirname -- "${BASH_SOURCE[0]}")/../.." && exec python3 -m pipeline.real.checks all "$@"
