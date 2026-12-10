# Scripts Directory (`scripts/`)

Interactive launchers and wrappers for running Docker, Gazebo worlds, the `MarsRover1` model, the PySide6 Control Station GUI (`GUI/control_station.py`), and the Autonomous-27 subsystems.

---

## Available Scripts

| Script | Responsibility | Common Flags / Modes |
| :--- | :--- | :--- |
| [`launch_system.sh`](launch_system.sh) | **Master Control Dashboard** | Interactive menu for Simulation, SLAM, Perception, Nav2, Full Stack, New GUI, and Clean Restart |
| [`run_docker.sh`](run_docker.sh) | **Start Dev/Operator Docker** | Starts `autonomous27:gui` dev/operator container (`GUI/` mounted at `/gui`, `ROS_DOMAIN_ID` forwarded) |
| [`enter_docker.sh`](enter_docker.sh) | **Enter Dev/Operator Docker** | Opens extra bash terminal inside running `autonomous27_container` |
| [`run_gui_docker.sh`](run_gui_docker.sh) | **One-Shot Sim + GUI Docker** | `--choose-world`, `--world <name>`, `--profile full-sim\|gazebo-teleop` (delegates to `Control/scripts/run_gui_docker.sh`) |
| [`enter_gui_docker.sh`](enter_gui_docker.sh) | **Enter One-Shot GUI Docker** | Opens interactive bash inside `autonomous27:gui` with ROS 2 Jazzy + `/tmp/gui_ws` sourced |
| [`launch_world.sh`](launch_world.sh) | **World Selector & Launcher** | `--list`, `--world <name\|idx>`, `--with-rover`, `--with-gui` (delegates to `worlds/launch_world.sh`) |
| [`spawn_rover.sh`](spawn_rover.sh) | **Spawn `MarsRover1`** | `--world <name\|idx>`, `--mode prod\|test` — spawns rover + ROS-Gazebo bridges into a running world |
| [`launch_sim.sh`](launch_sim.sh) | **Simulation & GUI Bringup** | Interactive menu + world picker: Production Sim, Production Sim + New GUI, Standalone Teleop + New GUI, World Only, New GUI Only |
| [`launch_new_gui.sh`](launch_new_gui.sh) | **New Control Station GUI** | Resolves `GUI/control_station.py` + Python (`PySide6`/`rclpy`); forwards `--rover`, `--gazebo-teleop`, `--profile`, `--world`, `--auto-connect` |
| [`launch_slam.sh`](launch_slam.sh) | **SLAM & State Estimation** | `--mode prod\|test`, `--node full\|ekf\|rtabmap\|slip\|ticks\|rviz` |
| [`launch_perception.sh`](launch_perception.sh) | **Perception & ArUco** | `--mode prod\|test`, `--node terrain\|marker\|action` |
| [`launch_planning.sh`](launch_planning.sh) | **Path Planning & Nav2** | `--mode prod\|test`, `--node bridge\|planner\|controller` |
| [`generate_all_diagrams.py`](generate_all_diagrams.py) | **Architecture Diagrams** | Regenerates documentation diagrams in `General_Docs/` |

---

## Quick Usage Examples

### 1. Run & Enter Docker (Dev / Simulation / Jetson Field Mode)

**Option A — Interactive Dev/Operator Container (`autonomous27:gui`, recommended):**
Mounts `Autonmous_Ws` at `/workspace` and host `GUI/` at `/gui` with both ROS 2 Jazzy and PySide6/VTK:

```bash
# Start container (auto-builds autonomous27:jazzy + autonomous27:gui if missing)
bash scripts/run_docker.sh

# Open extra terminals inside the same container:
bash scripts/enter_docker.sh
```

To connect the laptop GUI to a **real Jetson Orin Nano** on the same Wi-Fi/LAN (no Gazebo started on laptop):

```bash
ROS_DOMAIN_ID=42 bash scripts/run_docker.sh
# Inside the container:
bash scripts/launch_new_gui.sh --rover --profile hardware
```

**Option B — One-Shot Gazebo + MarsRover1 + GUI Container:**

```bash
# Pick world interactively (Full System profile)
bash scripts/run_gui_docker.sh --choose-world --profile full-sim

# Or launch a specific world directly
bash scripts/run_gui_docker.sh --world "final_world_R&A.world"

# Open another terminal inside that running container:
bash scripts/enter_gui_docker.sh
```

> Note: Running `GUI/RUN_GUI.sh` directly on Ubuntu 22.04 works for offline preview, ROV serial, and STL viewing, but cannot connect to ROS 2 Jazzy unless `rclpy` is installed natively (Ubuntu 24.04) or run via `scripts/run_docker.sh`.

---

### 2. Launch a World & Spawn `MarsRover1` Separately (Inside Docker / ROS 2 Jazzy)

```bash
# Terminal 1: Choose and start a Gazebo world
bash scripts/launch_world.sh

# Terminal 2: Spawn MarsRover1 into that running world
bash scripts/spawn_rover.sh --mode prod

# Terminal 3: Start the new Control Station GUI
bash scripts/launch_new_gui.sh --rover --auto-connect
```

> Tip: `bash scripts/launch_world.sh --with-gui` launches the chosen world, `MarsRover1`, `teleop_guard.py`, and the new GUI in one command.

---

### 3. Launch Simulation + Subsystems (Inside Docker / ROS 2 Jazzy)

```bash
# Interactive master menu
bash scripts/launch_system.sh

# Or modular terminals:
bash scripts/launch_sim.sh --mode prod_gui --world "final_world_R&A.world"
bash scripts/launch_slam.sh --mode prod
bash scripts/launch_perception.sh --mode prod
bash scripts/launch_planning.sh --mode prod
```

---

### 4. Standalone Subsystem Testing

```bash
# Standalone Perception
bash scripts/launch_sim.sh --mode prod --world "final_world_R&A.world"
bash scripts/launch_new_gui.sh --rover
bash scripts/launch_perception.sh --mode test

# Standalone Nav2
bash scripts/launch_sim.sh --mode test --world "final_world_R&A.world"
bash scripts/launch_planning.sh --mode test
```
