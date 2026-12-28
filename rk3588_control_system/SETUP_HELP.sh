#!/usr/bin/env bash
# Read-only: no flight, camera or service control, and no secrets.
set -eu
echo 'MANTA | Jetson Orin Nano + Pixhawk'
if [[ -r /proc/device-tree/model ]]; then
    printf 'Board    '
    tr -d '\000' < /proc/device-tree/model
    printf '\n'
fi
printf 'Kernel   %s\n' "$(uname -rm)"
if command -v node >/dev/null; then printf 'Node.js  %s\n' "$(node -v)"; fi
if command -v python3 >/dev/null; then printf 'Python   %s\n' "$(python3 -V)"; fi
if [[ -d /run/systemd/system ]] && command -v systemctl >/dev/null; then
    for unit in manta-backend manta-bridge manta-gimbal-stream manta-mediamtx \
                manta-whep-video-relay manta-stereo-depth manta-stereo-views manta-experiment-logger; do
        printf '%-27s %s\n' "$unit" "$(systemctl is-active "$unit.service" 2>/dev/null || :)"
    done
fi
cat <<'HELP'
Web      http://<Jetson address>:3000/
Source   ~/MANTA-Jetson/jetson_control_system
Guide    QUICKSTART_CN.md  |  docs/OPERATIONS.md
HELP
