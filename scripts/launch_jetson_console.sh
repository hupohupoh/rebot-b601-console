#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
if [[ ${1:-} != "" && ${1:-} != "--no-browser" ]]; then
    printf 'Usage: %s [--no-browser]\n' "$0" >&2
    exit 2
fi

if ! startup=$(python3 "$root/scripts/manage_service.py" start --allow-hardware 2>&1); then
    printf '%s\n' "$startup" >&2
    if [[ ${1:-} != "--no-browser" ]] && command -v zenity >/dev/null; then
        zenity --error --title="Rebot B601 示教控制台" --text="$startup" || true
    fi
    exit 1
fi
printf '%s\n' "$startup"
if ! bash "$root/scripts/connect_inference_jetson.sh"; then
    printf '%s\n' 'Inference tunnel unavailable; the console will still open.' >&2
fi
if [[ ${1:-} != "--no-browser" ]]; then
    xdg-open 'http://127.0.0.1:8765/#workspace'
fi
