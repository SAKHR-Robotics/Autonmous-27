# Operator entry points

[Launcher guide](README.md) · [Supervisor design](../Supervisor/doc/README.md)

The host starts or enters one Docker container. The operator runs the GUI or individual module scripts inside it. The combined Gazebo launcher delegates process ownership to ROS launch. The separate validation profiles check initial inputs before starting navigation. They do not continuously monitor readiness.
