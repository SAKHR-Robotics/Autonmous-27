# Runtime environment / docker

The desktop stage supplies Jazzy, Nav2, Gazebo, RTAB-Map and perception dependencies. The GUI layer adds operator libraries. Development mounts /workspace and the external GUI. One-shot GUI sessions use a separate build.

The [Jetson target](compose.jetson.yaml) runs a headless gateway with isolated micro-ROS agents. Use the [deployment guide](../scripts/deployment/README.md).

## Contents

[Docker_Beginners_Guide.pdf](Docker_Beginners_Guide.pdf) · [Dockerfile](Dockerfile) · [Dockerfile.gui](Dockerfile.gui) · [README.md](README.md) · [compose.gui.yaml](compose.gui.yaml) · [docker-compose.yml](docker-compose.yml) · [enter_docker.sh](enter_docker.sh) · [run_docker.sh](run_docker.sh)

## Integration limits

Host Humble and container Jazzy overlays are incompatible. Host networking can expose other publishers. A shared display does not imply shared mesh paths.

## Review step

Use a fresh Jazzy overlay, an unused ROS domain and a distinct Gazebo partition. Check DISPLAY and package prefixes before opening views.

[System architecture](../ARCHITECTURE.md)
