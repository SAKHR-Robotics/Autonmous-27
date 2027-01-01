# ROS 2 Jazzy containers

The independent [simulation backend](compose.simulation.yaml) and [GUI](compose.gui.yaml) share the desktop image. The [physical manager](compose.physical.yaml) builds the ROS packages from this workspace on the hardware host. The drive-only gateway can run separately if that build fails.

One [Dockerfile](Dockerfile) starts from ros:jazzy. The laptop builds desktop dependencies and the GUI layer. The Jetson builds the smaller jetson-drive target on ARM64. The same committed ROS sources can be used on both. Automatic builds use moving tags. Record accepted image digests when commissioning.

| Role | Compose file | Source and device access |
|---|---|---|
| Laptop development | [docker-compose.yml](docker-compose.yml) | Writable workspace, read-only GUI, host networking and privileged development container |
| Managed laptop simulation or USB bench | [compose.gui.yaml](compose.gui.yaml) | Read-only sources and temporary overlay. The bench host manages a separate USB agent |
| Jetson gateway | [compose.jetson.yaml](compose.jetson.yaml) | Read-only release, internal network, one selected device per agent via generated override |

## First desktop build

Use Docker Engine with Compose and a desktop session with DISPLAY and Xauthority. Run from Autonmous_Ws on the laptop.

```bash
docker build -t autonomous27:jazzy -f docker/Dockerfile docker
docker build -t autonomous27:gui -f docker/Dockerfile.gui docker
./scripts/launch_rover.sh simulation
```

Pull `docker pull microros/micro-ros-agent:jazzy` separately for laptop USB. The GUI checkout mounts at /gui. The desktop helper builds a missing GUI image if the desktop base exists. Rebuild explicitly after dependency changes.

## Jetson drive image

Use the [deployment commands](../scripts/deployment/README.md). The installer builds only the jetson-drive target, pulls the agent and leaves services stopped. The [Jetson manager](../scripts/jetson/README.md) supplies release, user, USB and environment settings. Run it through the laptop deployment script or from the installed Jetson release.

The gateway and agents use ROS domain 0 inside the isolated shakhr-jetson network. Only agents receive USB devices. The gateway runs with the SSH account UID and GID. [SSH forwarding](../Communication/README.md) connects the native laptop GUI to its Unix socket. No public ROS or command port is needed. This target excludes desktop applications, colcon builds, camera drivers and the physical autonomy stack.

## Current step: validate MarsRover1 from inside Docker

The existing container uses Jazzy/Harmonic. Enter it from the host, from
`Autonmous_Ws`:

```bash
bash scripts/enter_docker.sh
```

If no container is running, use `bash scripts/run_docker.sh` instead.
Inside the container, build only the rover and world packages, source the
container overlay, and start the empty-world baseline:

```bash
cd /workspace
bldpkg my_robot_description worlds
sros
bash scripts/launch_world_and_rover.sh --mode validate
```

This mode starts Gazebo, MarsRover1, sensor bridges, and standalone TF. It does
not open the Control Station or launch SLAM/navigation. Add `--headless` to run
without the Gazebo window. The default world is `empty_with_sensors.sdf`, which
currently includes colored camera test objects. Stop with Ctrl+C.

In a second host terminal, enter the same container and inspect the streams:

```bash
bash scripts/enter_docker.sh
```

Then inside that terminal:

```bash
sros
ros2 topic echo /joint_states_gz --once
ros2 topic echo /imu/data --once
ros2 topic hz /camera/image_raw
```

The GUI and simulator must use the same ROS domain and Gazebo partition when
operating together. `ROVER_INSTALL_DIR=/absolute/install/path` can select a
separate build overlay for `launch_world_and_rover.sh`; otherwise it prefers
`/root/ros_build/install`. Host Humble build outputs are not the container build.

For independent steering checks, stop the baseline launch and run
`bash scripts/launch_world_and_rover.sh --mode validate --steering independent`. This opens
no Control Station and enables steering-angle topics without propulsion. See
[the rover guide](../Rover/my_robot_description/README.md) for individual commands.

Hall encoder feedback for steering will be exposed as measured joint angles;
hardware conversion requires a known zero/reference and counts per revolution.
The planned ZED2i work targets ROS topics, message types, calibration, timestamps,
and frame conventions for perception deployment. The current camera remains a
generic RGB-D simulation until that separate step is implemented and checked.

## Building & Running on the Operator Laptop (`autonomous27:gui`)

From `Autonmous_Ws` (or `docker/`):

```bash
# Interactive dev/operator container (auto-builds autonomous27:jazzy & autonomous27:gui on first run)
bash scripts/run_docker.sh
# (Or from docker/: ./run_docker.sh)
```

---

## What to Run INSIDE the Laptop Container

Once `run_docker.sh` starts, your terminal prompt is `root@<hostname>:/workspace#` and your host `GUI/` folder is mounted at `/gui`:

### ⚡ Useful Aliases & Shortcuts (Pre-configured)

| Shortcut | What it does | Command it runs |
| :--- | :--- | :--- |
| `help` / `al` | **List all aliases** | Prints colorful cheatsheet of all shortcuts |
| `bld` | **Build workspace** | `colcon build --symlink-install` |
| `bldpkg <pkg>` | **Build single package** | `colcon build --symlink-install --packages-select <pkg>` |
| `bldclean` | **Clean build artifacts** | `rm -rf /root/ros_build/build /root/ros_build/install /root/ros_build/log` |
| `sros` | **Source ROS & Workspace** | `source /opt/ros/jazzy/setup.bash && source /root/ros_build/install/setup.bash` |
| `sb` / `src` | **Reload shell** | `source ~/.bashrc` |
| `edital` | **Edit aliases** | `nano ~/.bash_aliases` |
| `sim` | **Launch Mars Yard and rover** | `bash /workspace/scripts/launch_world_and_rover.sh` |
| `rviz` | **Launch RViz2** | `ros2 launch my_robot_description rviz_only.launch.py` |
| `teleop` | **Keyboard teleop** | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |

### Step 1: Build & Source the Workspace
```bash
bld
sros
```

### Step 2. Choose one entry point

Use `bash scripts/launch_rover.sh` on the desktop host to open the managed GUI, or
`bash scripts/launch_world_and_rover.sh` for Mars Yard and the rover alone.
See the [launcher guide](../scripts/README.md) for individual modules.

---

## Opening Additional Terminals inside the Running Container

```bash
bash scripts/enter_docker.sh
```
