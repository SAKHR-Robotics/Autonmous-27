#!/usr/bin/env bash
# ==============================================================================
# Launch the New PySide6 Rover Control Station GUI (GUI/control_station.py)
# ==============================================================================
# Resolves the sibling GUI directory and a Python interpreter that has PySide6
# (and rclpy when running in a ROS 2 environment).
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

resolve_gui_dir() {
    local cand
    for cand in \
        "${ROVER_GUI_DIR:-}" \
        "/gui" \
        "$WORKSPACE_ROOT/../../GUI" \
        "$WORKSPACE_ROOT/../../../GUI" \
        "$WORKSPACE_ROOT/../GUI"; do
        if [ -n "$cand" ] && [ -f "$cand/control_station.py" ]; then
            (cd "$cand" && pwd)
            return 0
        fi
    done
    return 1
}

resolve_gui_python() {
    local gui_dir="$1"
    local cand

    if [ -n "${ROVER_GUI_PYTHON:-}" ] && [ -x "${ROVER_GUI_PYTHON}" ]; then
        echo "$ROVER_GUI_PYTHON"
        return 0
    fi

    # Prefer an interpreter that has both PySide6 and rclpy (e.g. Docker /usr/bin/python3)
    for cand in /usr/bin/python3 python3 "$gui_dir/.venv/bin/python"; do
        if command -v "$cand" >/dev/null 2>&1 || [ -x "$cand" ]; then
            if "$cand" -c "import PySide6, rclpy" >/dev/null 2>&1; then
                command -v "$cand" 2>/dev/null || echo "$cand"
                return 0
            fi
        fi
    done

    # Fallback to an interpreter with PySide6 (host .venv or system python3)
    for cand in "$gui_dir/.venv/bin/python" /usr/bin/python3 python3; do
        if command -v "$cand" >/dev/null 2>&1 || [ -x "$cand" ]; then
            if "$cand" -c "import PySide6" >/dev/null 2>&1; then
                command -v "$cand" 2>/dev/null || echo "$cand"
                return 0
            fi
        fi
    done

    return 1
}

GUI_DIR="$(resolve_gui_dir)" || {
    echo "Error: Could not find GUI/control_station.py. Set ROVER_GUI_DIR." >&2
    exit 2
}

GUI_PYTHON="$(resolve_gui_python "$GUI_DIR")" || {
    echo "Error: Could not find a Python interpreter with PySide6. Set ROVER_GUI_PYTHON." >&2
    exit 2
}

if ! "$GUI_PYTHON" -c "import rclpy" >/dev/null 2>&1; then
    echo "Note: '$GUI_PYTHON' does not have rclpy; GUI will start in offline/preview mode." >&2
fi

export ROVER_WS_DIR="${ROVER_WS_DIR:-$WORKSPACE_ROOT}"
cd "$GUI_DIR"
exec "$GUI_PYTHON" "$GUI_DIR/control_station.py" "$@"
