#!/bin/bash
set -eu
D=$(cd -- "$(dirname -- "$0")" && pwd)
ROOT=$(cd "$D/../../../.." && pwd)
export LD_LIBRARY_PATH="$ROOT/.venv-gpu/cusparselt/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export YOLO_CONFIG_DIR="$ROOT/models/installed/runtime/stereo-ultralytics" YOLO_OFFLINE=true YOLO_AUTOINSTALL=false OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
exec "$ROOT/.venv-gpu/bin/python3" -u "$D/stereo_views.py"

