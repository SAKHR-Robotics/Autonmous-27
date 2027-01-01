#!/usr/bin/env bash
set -eu
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
manager="$root/scripts/jetson/rover.sh"
release="$(basename "$root")"
if [[ -d "$root/.git" || -f "$root/.git" ]]; then
    release=$(git -C "$root" rev-parse HEAD)
fi
if ! docker image inspect "shakhr/drive:$release" "shakhr/modules:$release" >/dev/null 2>&1; then
    "$manager" build
fi
if ! docker image inspect "shakhr/modules:$release" >/dev/null 2>&1; then
    echo 'Processing image unavailable. Use ./scripts/jetson/rover.sh manual for drive only.' >&2
    exit 1
fi
exec "$manager" physical
