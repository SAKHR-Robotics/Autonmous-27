# Shared launcher helpers

Desktop scripts source [desktop.sh](desktop.sh) to locate Docker, Xauthority and the GUI image. The managed container sources [build_overlay.sh](build_overlay.sh) to build selected packages into /tmp/gui_ws. These are helpers, not session commands.

Supervised simulation adds Gazebo packages to the core overlay. The USB monitor builds only the core. [Bringup](../../Bringup/README.md) selects clocks and topics. The Jetson launcher has no desktop dependency.
