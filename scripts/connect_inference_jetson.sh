#!/usr/bin/env bash
set -euo pipefail

runtime=${XDG_RUNTIME_DIR:-/run/user/$(id -u)}
socket="$runtime/rebot-wmh.sock"
if [[ ${1:-} == "--check" ]]; then
    exec ssh -S "$socket" -O check wmh
fi
if [[ ${1:-} != "" && ${1:-} != "--stop" ]]; then
    printf 'Usage: %s [--stop|--check]\n' "$0" >&2
    exit 2
fi

exec 9>"$runtime/rebot-wmh-tunnel.lock"
flock -w 8 -x 9
if ssh -S "$socket" -O check wmh >/dev/null 2>&1; then
    if [[ ${1:-} == "--stop" ]]; then
        ssh -S "$socket" -O exit wmh
    fi
    exit 0
fi
if [[ ${1:-} == "--stop" ]]; then exit 0; fi
if [[ -S "$socket" ]]; then rm -f -- "$socket"; fi

ssh -fNT -M -S "$socket" \
    -o BatchMode=yes -o StrictHostKeyChecking=yes -o ExitOnForwardFailure=yes \
    -o ConnectTimeout=15 -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
    -L 127.0.0.1:18065:127.0.0.1:18066 \
    -L 127.0.0.1:18067:127.0.0.1:18067 \
    -L 127.0.0.1:18068:127.0.0.1:18068 \
    -L 127.0.0.1:18069:127.0.0.1:18069 wmh 9>&-
