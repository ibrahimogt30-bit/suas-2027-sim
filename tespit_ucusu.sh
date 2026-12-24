#!/bin/bash
# Tam görev: SITL + Gazebo kamera (A8 mini taklidi) + C++ tespit programı. Gerçek zamanlı uçar.
#   ./tespit_ucusu.sh AD [ucus.py seçenekleri, ör. --qgc --ruzgar 7]      TUR=1 ./tespit_ucusu.sh kisa
cd "$(dirname "$(readlink -f "$0")")" || exit 1
AD=${1:-tespit}; shift
PY=~/venv-ardupilot/bin/python; export PYTHONPATH=.:$PYTHONPATH; D=cikti/$AD; mkdir -p "$D"; rm -rf "$D/gozcu"
$PY rota.py > "$D/rota.txt" || { cat "$D/rota.txt"; exit 1; }
$PY sim/a8_taklit.py ${A8:-} > "$D/a8.log" 2>&1 & A=$!
trap 'kill -TERM $G $A 2>/dev/null; wait' EXIT
for _ in $(seq 90); do grep -q hazır "$D/a8.log" && break; kill -0 $A 2>/dev/null || { cat "$D/a8.log"; exit 1; }; sleep 1; done
gozcu/calistir.sh gozcu/ayar.json "$D/gozcu" > "$D/gozcu.log" 2>&1 & G=$!
for _ in $(seq 60); do grep -q hazır "$D/gozcu.log" && break; kill -0 $G 2>/dev/null || { cat "$D/gozcu.log"; exit 1; }; sleep 1; done
$PY ucus.py --hiz 1 --ad "$AD" "$@"
wait $G; tail -1 "$D/gozcu.log"
$PY dogrula.py "$AD"
$PY degerlendir.py "$AD"
