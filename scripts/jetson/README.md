# Jetson service manager

After commissioning, run `./scripts/launch_rover.sh physical` from the installed workspace. This starts all enabled agents, the manual gateway and optional processing manager. If the processing image fails to build, use the separate telemetry and drive-only modes. Physical autonomy remains preview only.

[rover.sh](rover.sh) runs on the Orin. The laptop [deploy script](../deployment/README.md) invokes it over SSH. For direct inspection on the Jetson use

```bash
cd ~/Desktop/SAKHR/Autonmous
./scripts/jetson/rover.sh status
./scripts/jetson/rover.sh logs
```

`build` pulls the micro-ROS image and builds the headless gateway during installation. `telemetry [--board NAME | --all]` and `manual` create the [selected agents](../../Hardware/micro_ros/README.md) and gateway. A socket means the gateway is listening. Confirm board identity, feedback and disarmed state separately.

`enter` opens a ROS shell in the gateway service named drive. `stop` tears down this project. Stop before installing or changing profiles. Closing the GUI leaves services running. No boot service is installed. The old gateway.py points to [Communication](../../Communication/README.md).
