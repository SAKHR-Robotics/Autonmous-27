# Laptop to Jetson connection

The [laptop launcher](../scripts/deployment/connect.sh) opens an SSH tunnel to a private Unix socket at `~/.shakhr/run/drive.sock` on the Orin. The laptop GUI uses `rover_remote.py`. [gateway.py](gateway.py) runs in the Jetson container. ROS traffic stays on its internal network. Only one operator connects at a time.

Each newline-delimited JSON frame contains the session mode, board identities and states, wheel feedback, phase, target, authorization generation and a one-use challenge. The GUI replies with the challenge, generation, action, drive, yaw and speed. Read-only sessions reject arming and nonzero motion. Diagnostics also rejects a manual gateway.

In manual mode the Jetson limits speed to 20 RPM, expires an active request after 200 ms and uses the [drive bridge](../Hardware/boards/hv_d/README.md) locally. The GUI checks its input loop against 150 ms. Reconnect requires fresh authorization. Keep the independent cutoff available during [commissioning](../General_Docs/4-Hardware/README.md#jetson-migration).

Closing the GUI closes the tunnel. Use `./scripts/deployment/deploy.sh stop` separately. This service carries neither video nor autonomous goals.
