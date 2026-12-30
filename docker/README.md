# Autonomous Rover Docker Guide

This directory contains the Docker configuration for running the **Autonomous Rover (Autonomous-27)** workspace in **ROS 2 Jazzy** with full GUI (RViz2 & Gazebo) and GPU hardware acceleration.

---

## Jetson drive image

[compose.jetson.yaml](compose.jetson.yaml) selects the `jetson-drive` stage of the existing Dockerfile. Both targets use `ros:jazzy`. The last stage remains the desktop default. The Jetson mounts a committed workspace snapshot read-only and runs the Python gateway directly. It skips colcon, Gazebo, desktop packages and GPU dependencies. This stage covers drive feedback and manual operation only.

The `shakhr-jetson` project runs the serial agent and drive service on an internal Docker network on domain 0. Only the agent gets USB access. Only the drive service gets the operator socket directory, with the SSH user's UID and GID. No network ports are published. Use [the launcher](../scripts/README.md#jetson-over-ssh) to supply the device, release and account settings. The images use moving Jazzy tags. Record the digests for each accepted build before production use.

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

---

## 🐳 1. Two Layered Images: Jetson Orin Nano vs. Operator Laptop

| Machine | Image | Dockerfile | What runs inside |
| :--- | :--- | :--- | :--- |
| **Jetson Orin Nano (ARM64)** | `autonomous27:jazzy` | [`Dockerfile`](Dockerfile) | Headless ROS 2 Jazzy stack (`rover_slam`, Perception, Nav2, Control). No Qt/PySide6 GUI bloat. |
| **Operator / Dev Laptop (x86_64, Ubuntu 22.04)** | `autonomous27:gui` | [`Dockerfile.gui`](Dockerfile.gui) (`FROM autonomous27:jazzy`) | Everything in `autonomous27:jazzy` **plus** `PySide6`, `pygame`, and `vtk`. Mounts host `GUI/` live at `/gui` for both Gazebo simulation and field control of the Jetson. |

> Why `autonomous27:gui` on the laptop? An Ubuntu 22.04 host runs Python 3.10 and cannot install native ROS 2 Jazzy (`rclpy`) packages. Running the mounted host `GUI/` inside `autonomous27:gui` gives `PySide6` + `vtk` + matching ROS 2 Jazzy DDS over `network_mode: host`.

---

## 📋 2. Host Machine Setup (Prerequisites)

If Docker is not installed on your host Linux machine, run these commands once:

### Step A: Install Docker & Docker Compose
```bash
sudo apt update
sudo apt install -y docker.io docker-compose-v2 docker-buildx-plugin
```

### Step B: Enable & Start Docker Service
```bash
sudo systemctl enable --now docker
```

### Step C: Run Docker Without `sudo`
```bash
sudo usermod -aG docker $USER
newgrp docker
```

*(Optional: For NVIDIA GPU hardware acceleration in Gazebo/RViz)*
```bash
sudo apt install -y nvidia-container-toolkit
sudo systemctl restart docker
```

---

## 🚀 3. Building & Running on the Operator Laptop (`autonomous27:gui`)

From `Autonmous_Ws` (or `docker/`):

```bash
# Interactive dev/operator container (auto-builds autonomous27:jazzy & autonomous27:gui on first run)
bash scripts/run_docker.sh
# (Or from docker/: ./run_docker.sh)
```

---

## 💻 4. What to Run INSIDE the Laptop Container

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

## 🪟 5. Opening Additional Terminals inside the Running Container

```bash
bash scripts/enter_docker.sh
```

---

## 🤖 6. Deploying on the Jetson Orin Nano (`autonomous27:jazzy`)

On the Jetson Orin Nano (ARM64), build and run **`autonomous27:jazzy`** only (never `Dockerfile.gui`):

### Step 1: Build `autonomous27:jazzy` on the Jetson
```bash
cd ~/Autonmous-27/Autonmous_Ws
docker build -t autonomous27:jazzy -f docker/Dockerfile .
```

### Step 2: Run Headless Container on the Jetson
Use `--network host` and `--ipc host`, set a team `ROS_DOMAIN_ID` (e.g. `42`) and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, and pass through hardware devices (cameras, CAN/serial):

```bash
docker run -it --rm \
  --name jetson_rover \
  --network host \
  --ipc host \
  --privileged \
  -e ROS_DOMAIN_ID=42 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -v ~/Autonmous-27/Autonmous_Ws:/workspace:rw \
  -v /dev:/dev \
  autonomous27:jazzy bash
```
*(Add `--runtime nvidia` if using NVIDIA L4T container runtime on JetPack.)*

### Step 3: Build & Start the Rover Stack Inside the Jetson Container
```bash
colcon build --symlink-install
source install/setup.bash

# Launch hardware drivers / SLAM / Perception / Nav2 (no Gazebo on Jetson)
bash scripts/launch_slam.sh --mode prod --use-sim-time false
bash scripts/launch_perception.sh --mode prod --use-sim-time false
bash scripts/launch_planning.sh --mode prod --use-sim-time false
```

---

## 📡 7. How the Laptop GUI Talks to the Jetson ROS 2 Stack

Because both containers use **`network_mode: host`**, ROS 2 FastDDS talks directly over the shared rover Wi-Fi / Ethernet LAN with no port forwarding needed:

1. **Put both Laptop and Jetson on the same subnet** (e.g. `192.168.10.x`).
2. **Match `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` on both machines:**
   - Jetson: `ROS_DOMAIN_ID=42`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`
   - Laptop (`autonomous27:gui`):
     ```bash
     ROS_DOMAIN_ID=42 bash scripts/run_docker.sh
     ```
3. **Allow FastDDS discovery traffic (UDP ports `7400-7500` / multicast)** if Ubuntu firewall (`ufw`) is enabled:
   ```bash
   sudo ufw allow proto udp from 192.168.10.0/24 port 7400:7500
   ```
4. **Verify discovery inside the laptop container before driving:**
   ```bash
   ros2 topic list
   ros2 topic hz /imu/data
   ```
5. **Launch the New Control Station GUI in Hardware mode** (from inside the laptop container):
   ```bash
   /usr/bin/python3 /gui/control_station.py --rover --profile hardware
   ```
   - Click **CONNECT ROS 2** -> telemetry (`/odometry/filtered`, `/imu/data`, `/wheel/ticks`, `/map`, `/plan`, cameras) streams live from the Jetson (`use_sim_time:=false`).
   - *(Note: If the operator laptop runs **Ubuntu 24.04 with native ROS 2 Jazzy**, you can skip Docker on the laptop and run `ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp python3 GUI/control_station.py --rover --profile hardware` directly.)*

---

## 📁 8. How This Docker Setup Works

1. **`Dockerfile` (`autonomous27:jazzy`)**: Builds the ROS 2 Jazzy base with Nav2, RTAB-Map, Robot Localization, Gazebo (`ros_gz`), OpenCV, PCL tools, and Python dependencies (used on **Jetson** and as the base layer on laptops).
2. **`Dockerfile.gui` (`autonomous27:gui`)**: Adds `PySide6`, `pygame`, and `vtk` on top of `autonomous27:jazzy` without modifying the Jetson image.
3. **`docker-compose.yml`**: Runs `autonomous27:gui` with `network_mode: host`, `ipc: host`, X11 display forwarding, GPU access, `Autonmous_Ws` mounted at `/workspace`, and host `GUI/` mounted read-only at `/gui`.
4. **`compose.gui.yaml`**: One-shot standalone GUI + Gazebo + `teleop_guard.py` session (`ROVER_WORLD`, `ROVER_GUI_PROFILE`).
