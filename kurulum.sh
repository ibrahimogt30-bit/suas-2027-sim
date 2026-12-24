#!/bin/bash
# Depoda olmayan dosyaları indirir: ONNX Runtime, YOLO26 modelleri, Gazebo modelleri.   ./kurulum.sh [ort] [model] [gazebo]
set -e; cd "$(dirname "$(readlink -f "$0")")"; [ $# -eq 0 ] && set -- ort model gazebo
indir() { [ -s "$2" ] || { echo "indiriliyor: $2"; curl -fL --retry 3 -o "$2.yarim" "$1" && mv "$2.yarim" "$2"; }; }
for is in "$@"; do case $is in
ort) V=onnxruntime-linux-x64-gpu_cuda13-1.32.0
     [ -d gozcu/ucuncu/$V ] || { indir https://github.com/microsoft/onnxruntime/releases/download/v1.32.0/$V.tgz gozcu/ucuncu/ort.tgz; tar -xzf gozcu/ucuncu/ort.tgz -C gozcu/ucuncu; rm gozcu/ucuncu/ort.tgz; } ;;
model) mkdir -p gozcu/model
     indir https://huggingface.co/dronefreak/visdrone-yolo26m/resolve/main/model.safetensors gozcu/model/visdrone26m.safetensors
     indir https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26m.pt gozcu/model/yolo26m.pt
     echo "ONNX'e çevirmek için: .venv-model/bin/python gozcu/model_cevir.py" ;;
gazebo) for m in "Rescue Randy" Suitcase1 Suitcase2; do d=sim/modeller/${m// /_}
     [ -d "$d" ] || { mkdir -p sim/modeller; indir "https://fuel.gazebosim.org/1.0/OpenRobotics/models/${m// /%20}.zip" "$d.zip"; mkdir "$d"; unzip -q "$d.zip" -d "$d"; rm "$d.zip"; }; done ;;
*) echo "bilinmeyen: $is"; exit 1 ;;
esac; done; echo tamam
