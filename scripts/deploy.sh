#!/usr/bin/env bash
set -eu
deploy="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/deployment/deploy.sh"
if [[ ${1:-install} == install ]]; then "$deploy" check; fi
exec "$deploy" "$@"
