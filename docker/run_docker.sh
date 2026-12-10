#!/bin/bash

# Allow local root and docker access to X11 display server for RViz2 / Gazebo GUIs
xhost +local:root >/dev/null 2>&1
xhost +local:docker >/dev/null 2>&1

# Auto-handle permission denied by invoking with sg docker if needed
if ! docker ps >/dev/null 2>&1; then
    if sg docker -c "docker ps" >/dev/null 2>&1; then
        exec sg docker -c "$0 $*"
    else
        echo "⚠️ Docker permission denied for your current user!"
        echo "   Please run: newgrp docker"
        echo "   Or run: sudo ./run_docker.sh"
        echo "   (To fix permanently across all terminals: Log out of Ubuntu and log back in)."
        exit 1
    fi
fi

# Navigate to script directory and ensure both autonomous27:jazzy and autonomous27:gui exist
CDIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
cd "$CDIR" || exit

if ! docker image inspect autonomous27:jazzy >/dev/null 2>&1; then
    echo "Building base image autonomous27:jazzy from docker/Dockerfile..."
    docker build -t autonomous27:jazzy -f "$CDIR/Dockerfile" "$CDIR/.."
fi

if ! docker image inspect autonomous27:gui >/dev/null 2>&1; then
    echo "Building laptop GUI+ROS image autonomous27:gui from docker/Dockerfile.gui..."
    docker build -t autonomous27:gui -f "$CDIR/Dockerfile.gui" "$CDIR"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
docker compose run --name autonomous27_container --rm autonomous_rover bash
