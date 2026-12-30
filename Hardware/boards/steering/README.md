# STM 2 · Steering

Disabled by default. [steering_bridge.py](steering_bridge.py) only decodes the 20 Hz Float32MultiArray from `/steering_node` on `/steer_state`. Each group follows FL, FR, RL, RR.

| Indices | Meaning |
|---|---|
| 0–3 and 4–7 | Measured and target angles in degrees |
| 8 | Motor enable flag |
| 9–12 | Fault codes. 0 clear, 1 stuck, 2 wrong direction, 3 out of range, 4 uncalibrated |
| 13–16 and 17–20 | Encoder counts and motor power in percent |

After [USB setup](../../micro_ros/README.md) inspect angles and fault codes with `telemetry --board steering`. The gateway never publishes `/steer_enable` or `/steer_cmd`. Verify mechanical zero, limits and fault recovery separately before designing actuation.
