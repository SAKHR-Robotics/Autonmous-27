#!/usr/bin/env bash
# Compatibility for old desktop shortcuts, including --rover.
exec bash "$(dirname "${BASH_SOURCE[0]}")/launch_rover.sh" "$@"
