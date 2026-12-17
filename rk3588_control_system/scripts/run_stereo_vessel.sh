#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
mount="$root/data/calibration/stereo-to-body.json"
optical="$root/data/calibration/stereo-usb-1280x720.npz"
# 01 and 03 advertise identical USB IDs. Never follow the shared by-id
# symlink, which may resolve to the other camera after a power cycle.
left_camera=/dev/v4l/by-path/platform-3610000.usb-usb-0:1.4.1:1.0-video-index0
gpu="$root/.venv-gpu"
preview_dir=${RUNTIME_DIRECTORY:-"$root/data/runtime"}
export LD_LIBRARY_PATH="$gpu/cusparselt/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export YOLO_CONFIG_DIR="$root/models/installed/runtime/stereo-ultralytics"
export YOLO_OFFLINE=true YOLO_AUTOINSTALL=false OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2
mkdir -p "$YOLO_CONFIG_DIR" "$root/data/runtime"

calibration=()
if [[ -f "$mount" ]]; then calibration=(--calibration "$mount"); fi
exec /usr/bin/node "$root/scripts/stereo_observation_producer.mjs" \
  --task-server http://127.0.0.1:3000 --sensor stereo-front --model-root "$root/models/installed/dual-zws20261214-174054" "${calibration[@]}" \
  --upstream "$gpu/bin/python3" --upstream-arg -u --upstream-arg "$root/scripts/stereo_vessel_worker.py" \
  --upstream-arg --calibration --upstream-arg "$optical" \
  --upstream-arg --device --upstream-arg "$left_camera" \
  --upstream-arg --preview --upstream-arg "$preview_dir/stereo-front.jpg" \
  --upstream-arg --record-experiment
