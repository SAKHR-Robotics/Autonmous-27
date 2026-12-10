#!/usr/bin/env bash
# Compatibility wrapper delegating to testing/launch_world_and_rover.sh
set -e
exec bash "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/launch_world_and_rover.sh" "$@"
