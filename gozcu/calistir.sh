#!/bin/bash
# PC'de CUDA kitaplıkları .venv-model içindedir; Jetson'da JetPack'inkiler kullanılır.
D="$(dirname "$(readlink -f "$0")")"; S="$D/../.venv-model/lib/python3.12/site-packages/nvidia"
export LD_LIBRARY_PATH="$S/cudnn/lib:$S/cu13/lib:$(ls -d "$S"/*/lib 2>/dev/null | tr '\n' ':')$LD_LIBRARY_PATH"
exec "$D/build/gozcu" "$@"
