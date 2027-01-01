"""Physical transforms and odometry. Motion stays with the dedicated drive gateway."""
import os
from pathlib import Path
import runpy
import sys
from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID') != '0':
        raise RuntimeError('Physical bringup requires the private domain 0 network')
    root = Path(__file__).resolve().parents[2]
    model = root / 'Rover/my_robot_description'
    build = runpy.run_path(str(model / 'launch/mars_rover1_description.py'))['build_description']
    description = build(str(model / 'urdf/MarsRover1.urdf'), str(model), enable_sensors=False)
    encoder = root / 'Hardware/boards/hv_d/encoder_config.yaml'
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='screen'),
        ExecuteProcess(cmd=['ros2', 'launch', 'rover_slam', 'encoder.launch.py',
                            'input_mode:=wheel_state', f'params_file:={encoder}'], output='screen'),
        ExecuteProcess(cmd=[sys.executable, '-m', 'rover_supervisor.module_manager', 'physical'],
                       cwd=str(root / 'Supervisor'), output='screen', on_exit=Shutdown()),
    ])
