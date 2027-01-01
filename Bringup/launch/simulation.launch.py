"""Single articulated Gazebo backend. The operator client has a separate lifetime."""
import sys
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    root = Path(__file__).resolve().parents[2]
    gazebo = Path(get_package_share_directory('my_robot_description')) / 'launch/gazebo.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='final_world_R&A.world'),
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo)), launch_arguments={
            'world': LaunchConfiguration('world'), 'gui': LaunchConfiguration('gui'),
            'rocker_suspension': 'true', 'steering_mode': 'coordinated',
            'bridge_sim_tf': 'false', 'publish_map_tf': 'false', 'publish_camera_tf': 'false',
        }.items()),
        ExecuteProcess(cmd=[sys.executable, '-m', 'rover_supervisor.simulation',
                            '--ros-args', '-p', 'use_sim_time:=true'],
                       cwd=str(root / 'Supervisor'), output='screen', on_exit=Shutdown()),
        ExecuteProcess(cmd=[sys.executable, '-m', 'rover_supervisor.module_manager', 'simulation'],
                       cwd=str(root / 'Supervisor'), output='screen', on_exit=Shutdown()),
    ])
