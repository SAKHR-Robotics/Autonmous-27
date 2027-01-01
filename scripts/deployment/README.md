# Laptop deployment and connection

The shortcut `./scripts/deploy.sh install` runs the local checks first. A failed optional module build prints a warning and leaves the drive release available. After commissioning, start `./scripts/deploy.sh manual` for drive only or `./scripts/deploy.sh physical` with the processing manager. Open `../../GUI/launch_gui.sh jetson` from a second laptop terminal. Disarm and close the GUI before `./scripts/deploy.sh stop`.

Run these scripts from Autonmous_Ws on the laptop. Configure SSH alias `orin` or export `JETSON_HOST=user@address` in each terminal. Use the matching sibling GUI checkout. For a different native GUI location export `ROVER_GUI_DIR` with its absolute path. Install GUI requirements in its .venv for remote use.

Before connecting the Jetson, run `./scripts/deployment/deploy.sh check` on the laptop. It imports the native GUI, reads the board registry, checks release paths and requires a clean workspace. It opens no SSH or USB connection. Installation separately checks remote architecture, tools, Docker access and running services before transferring the archive.

1. Run `./scripts/deployment/deploy.sh info`. The SSH account needs access to the Docker server and Compose. Resolve any Docker socket denial before installing.
2. Run `./scripts/deployment/deploy.sh install` with a clean committed checkout. The default action without arguments is also install.
3. With hardware secured, power isolated and USB identity confirmed, run `./scripts/deployment/deploy.sh telemetry`. Use [board selection](../../Hardware/micro_ros/README.md) for additional sensors.
4. Run `./scripts/launch_rover.sh diagnostics`. This calls [connect.sh](connect.sh) and launches the native GUI over an SSH socket. Check the Hardware tab.
5. Close the GUI and run `./scripts/deployment/deploy.sh stop`. Follow [manual commissioning](../../General_Docs/4-Hardware/README.md#jetson-migration) before starting manual mode.

[deploy.sh](deploy.sh) streams a Git archive of the ROS checkout to `~/Desktop/SAKHR/.Autonmous-releases/<commit>` on the Jetson. It points `~/Desktop/SAKHR/Autonmous` at the release after a successful build. Existing unrelated directories are preserved. The sibling GUI, firmware repositories and local untracked files stay on the laptop. The tracked simulation sources transfer but stay idle.

Keep the release directories unchanged. They consume storage per revision. For rollback, stop the project and install a known good clean revision with a matching GUI. See [all actions](../README.md#jetson-over-ssh).
