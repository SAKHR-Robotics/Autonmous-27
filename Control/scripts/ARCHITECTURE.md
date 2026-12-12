# Manual control / scripts

Source utilities and entry points support operation outside the core algorithm.

The external dashboard publishes /cmd_vel_manual. The source-run guard accepts forward and yaw commands, caps them at 0.5 m/s and 1 rad/s, and sends zero after 0.3 s without a fresh command. It publishes every 0.05 s.

## Contents

[run_gui_docker.sh](run_gui_docker.sh) · [run_gui_teleop.sh](run_gui_teleop.sh) · [teleop_guard.py](teleop_guard.py)

## Integration limits

The manual guard and autonomous command chain both target /cmd_vel. There is no shared command selector here. Running both can interleave motion and stop commands. Hardware feedback remains outside this stack.

## Review step

Keep manual simulation separate. Inspect publisher ownership and observe zero on release, invalid input and timeout.

[System architecture](../../ARCHITECTURE.md)
