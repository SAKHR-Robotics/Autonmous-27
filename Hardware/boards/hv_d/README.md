# STM 1 · Drive and drill

[blackpill_bridge.py](blackpill_bridge.py) is shared between the laptop USB session and Jetson manual mode. It receives signed RPM in FL, FR, RL, RR order, checks the ROS endpoints, requests authorization on `/drive/arm` and waits for feedback before sending motion on `/wheel_cmd`. Feedback comes from `/T_DBlackPill` on `/wheel_state` with 23 or 24 finite fields. Index 22 acknowledges ARM. Index 23, when present, reports the peak command gap.

The Jetson manual profile caps commands at 20 RPM and keeps the drill neutral. The firmware still needs the expected drill endpoints. Jetson telemetry creates no motor publishers. Use [FastDeploy](../../../Control/docs/FastDeploy.md) for local USB drilling.

[encoder_config.yaml](encoder_config.yaml) feeds the physical monitoring launch. Confirm wheel radius, track and ticks per revolution on the real rover before relying on distance. Change USB identity in [the registry](../../micro_ros/README.md), outside the bridge.
