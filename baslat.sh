#!/bin/bash
# QGroundControl'ü açar ve 5 turluk görevi gerçek zamanlı uçurur. Ör: ./baslat.sh --hiz 5
cd "$(dirname "$(readlink -f "$0")")" || exit 1
source ~/venv-ardupilot/bin/activate
exec python3 ucus.py --qgc --ad canli "$@"
