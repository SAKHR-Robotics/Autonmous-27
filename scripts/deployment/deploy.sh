#!/usr/bin/env bash
# From the laptop. Upload only committed files, never switch an active rover.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
host="${JETSON_HOST:-orin}"
case "${1:-install}" in
    info)
        exec ssh -- "$host" 'uname -m; cat /etc/nv_tegra_release /etc/os-release; free -h; df -h "$HOME"; docker version; docker compose version; ls -l /dev/serial/by-id/'
        ;;
    status|logs|stop|telemetry|manual|enter)
        options=()
        if [[ $1 == enter ]]; then options=(-t); fi
        exec ssh "${options[@]}" -- "$host" "cd ~/.shakhr/current && exec bash scripts/jetson/rover.sh $1"
        ;;
    install) ;;
    *) echo 'Usage: deploy.sh [info|install|telemetry|manual|stop|status|logs|enter]' >&2; exit 2 ;;
esac
if [[ -n "$(git status --porcelain)" ]]; then
    echo 'Commit or resolve local changes first. Only the selected Git revision is deployed.' >&2
    exit 1
fi
revision="$(git rev-parse HEAD)"
echo "Deploying tracked files at $revision to $host. This does not start motors or services."
# The temporary extraction directory cannot replace an existing checkout.
git archive --format=tar.gz "$revision" | ssh -T -- "$host" "bash -c '$(cat <<'REMOTE'
set -euo pipefail
umask 077
base="$HOME/.shakhr"
mkdir -p "$base/releases"
exec 9>"$base/install.lock"
flock -n 9 || { echo "Installation already running" >&2; exit 1; }
check_idle() {
    active="$(docker ps -q --filter label=com.docker.compose.project=shakhr-jetson)"
    [[ -z "$active" ]] || { echo "Stop the running Jetson session before installing" >&2; exit 1; }
}
check_idle
release="$base/releases/$1"
if [[ -e "$release" ]]; then
    cat >/dev/null
else
    stage="$(mktemp -d "$base/releases/incoming.XXXXXXXX")"
    tar -xzf - -C "$stage"
    mv "$stage" "$release"
fi
bash "$release/scripts/jetson/rover.sh" build </dev/null
check_idle
if [[ -e "$base/current" && ! -L "$base/current" ]]; then
    echo "Existing current directory is not a release link. Leaving it untouched." >&2
    exit 1
fi
ln -sfnT "$release" "$base/current"
echo "Installed $1. Start with deploy.sh telemetry."
REMOTE
)' install $revision"
