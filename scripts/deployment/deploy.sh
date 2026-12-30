#!/usr/bin/env bash
# From the laptop. Upload only committed files, never switch an active rover.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
host="${JETSON_HOST:-orin}"
destination=Desktop/SAKHR/Autonmous
case "${1:-install}" in
    info)
        exec ssh -T -- "$host" 'bash -s' <<'INFO'
uname -m
cat /etc/nv_tegra_release /etc/os-release
free -h
df -h "$HOME"
id
result=0
if ! docker version; then
    echo "Install blocked. Check Docker daemon access for this SSH account." >&2
    ls -l /var/run/docker.sock
    result=1
fi
docker compose version || result=1
if [[ -d /dev/serial/by-id ]]; then
    ls -l /dev/serial/by-id/
else
    echo "No serial IDs detected. Installation can proceed without USB. Telemetry and manual need the board." >&2
    ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true
fi
exit "$result"
INFO
        ;;
    status|logs|stop|telemetry|manual|enter)
        options=()
        if [[ $1 == enter ]]; then options=(-t); fi
        exec ssh "${options[@]}" -- "$host" "cd ~/$destination && exec bash scripts/jetson/rover.sh $1"
        ;;
    install) ;;
    *) echo 'Usage: deploy.sh [info|install|telemetry|manual|stop|status|logs|enter]' >&2; exit 2 ;;
esac
if [[ -n "$(git status --porcelain)" ]]; then
    echo 'Commit or resolve local changes first. Only the selected Git revision is deployed.' >&2
    exit 1
fi
revision="$(git rev-parse HEAD)"
echo "Deploying tracked files at $revision to $host:~/$destination. This does not start motors or services."
# The temporary extraction directory cannot replace an existing checkout.
git archive --format=tar.gz "$revision" | ssh -T -- "$host" "bash -c '$(cat <<'REMOTE'
set -euo pipefail
umask 077
current="$HOME/$2"
releases="$(dirname "$current")/.Autonmous-releases"
mkdir -p "$HOME/.shakhr" "$releases"
exec 9>"$HOME/.shakhr/install.lock"
flock -n 9 || { echo "Installation already running" >&2; exit 1; }
check_idle() {
    if [[ -e "$current" || -L "$current" ]]; then
        if [[ ! -L "$current" || "$(readlink "$current")" != "$releases/"* ]]; then
            echo "Existing $current is not a managed release link. Leaving it untouched." >&2
            exit 1
        fi
    fi
    active="$(docker ps -q --filter label=com.docker.compose.project=shakhr-jetson)"
    [[ -z "$active" ]] || { echo "Stop the running Jetson session before installing" >&2; exit 1; }
}
check_idle
release="$releases/$1"
if [[ -e "$release" ]]; then
    cat >/dev/null
else
    stage="$(mktemp -d "$releases/incoming.XXXXXXXX")"
    tar -xzf - -C "$stage"
    mv "$stage" "$release"
fi
bash "$release/scripts/jetson/rover.sh" build </dev/null
check_idle
ln -sfnT "$release" "$current"
echo "Installed $1 at $current. Start with deploy.sh telemetry."
REMOTE
)' install $revision $destination"
