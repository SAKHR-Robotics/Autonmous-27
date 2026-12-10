# MarsRover1

[`my_robot_description`](my_robot_description/README.md) contains the only active
rover model, MarsRover1, including its CAD meshes, Gazebo sensor/drive adaptation,
and launch files. The ROS package name is retained for launch compatibility.

World assets live in [`../worlds`](../worlds/README.md). The existing external
GUI integration lives in [`../Control`](../Control/README.md).

See the package README for the actual sensor/actuator inventory and launch
commands. The old primitive Xacro rover and duplicate CAD package are removed.
