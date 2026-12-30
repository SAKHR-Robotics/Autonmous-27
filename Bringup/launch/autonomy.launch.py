"""Shared autonomy pipeline for supervised Gazebo and physical monitoring."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    environment = LaunchConfiguration('rover_environment').perform(context)
    simulated = environment == 'simulation'
    domain = '175' if simulated else '0'
    if os.environ.get('ROS_DOMAIN_ID') != domain:
        raise RuntimeError(f'{environment} requires ROS_DOMAIN_ID={domain}')

    if simulated:
        odometry = dict(launch_encoder='false', odom_topic='/odom')
        output = '/cmd_vel_auto'
    else:
        params = Path(__file__).resolve().parents[2] / 'Hardware' / 'boards' / 'hv_d' / 'encoder_config.yaml'
        odometry = dict(launch_encoder='true', encoder_input_mode='wheel_state',
                        encoder_params_file=str(params), odom_topic='/wheel/odom_raw')
        # Physical navigation is read-only until a hardware supervisor is commissioned.
        output = '/competition/velocity_preview'

    def module(package, filename, **settings):
        path = Path(get_package_share_directory(package)) / 'launch' / filename
        settings['use_sim_time'] = 'true' if simulated else 'false'
        return GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=settings.items())])

    return [
        module('rover_slam', 'slam_bringup.launch.py', **odometry),
        module('terrain_geometry', 'terrain.launch.py', terrain_profile='mars_rover1'),
        module('erc_path_planner', 'path_planning.launch.py', use_slam='true',
               autostart='false', guard_output=output),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rover_environment', choices=['simulation', 'physical']),
        OpaqueFunction(function=setup),
    ])
