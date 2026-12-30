# One serial agent per selected STM

[boards.yaml](boards.yaml) uses the JSON subset of YAML. Keep double quotes, lowercase booleans and no comments. The Jetson host, laptop USB launcher and Supervisor share this file. The old Supervisor boards.json path is a compatibility link. Each enabled entry needs a unique agent name, client and feedback topic, ROS message type, positive timeout and baud rate. Keep drive enabled.

## Enable steering or IMU

1. With actuator power isolated, identify the board on the Jetson by comparing `ls -l /dev/serial/by-id/` before and after plugging it in. If two boards share an identity, fix their firmware serials first.
2. Put the absolute verified path in the board's `device` field or in a one-line file on the Jetson at `~/.shakhr/steering-device` or `~/.shakhr/imu-device`. The file takes priority. The drive equivalent is `~/.shakhr/drive-device`. Never assign by ttyACM number.
3. In the laptop checkout, check the firmware contract and change only the ready board to `"enabled": true`. Commit the change.
4. Close the GUI, stop any previous Jetson session and install the revision. Use [deployment commands](../../scripts/deployment/README.md).
5. Run the example below from the laptop. Substitute `imu` for steering as needed.

```bash
./scripts/deployment/deploy.sh telemetry --board steering
./scripts/launch_rover.sh diagnostics
```

[agents.py](agents.py) resolves the by-id links, rejects duplicate selections of a port and checks visible Docker device mappings. It writes a Compose override to `~/.shakhr/agents.json`. Never edit the generated file. Stop any other serial tools first. Native programs and privileged containers can also hold a port.

Manual selects only drive. Telemetry defaults to drive. `--all` selects every enabled board. Close diagnostics and stop the project before unplugging devices, changing selection or upgrading. Recreate the session after a USB reconnect.
