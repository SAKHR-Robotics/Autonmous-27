"""Physical mapping and navigation diagnostics. Motor authority stays with USB manual control."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID') != '0':
        raise RuntimeError('Competition monitoring requires the physical ROS domain 0')

    def module(package, filename, **settings):
        path = Path(get_package_share_directory(package)) / 'launch' / filename
        return GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments={'use_sim_time': 'false', **settings}.items())])

    return LaunchDescription([
        module('rover_slam', 'slam_bringup.launch.py',
               launch_encoder='true', encoder_input_mode='wheel_state',
               encoder_params_file=str(Path(__file__).with_name('blackpill_encoder.yaml')),
               odom_topic='/wheel/odom_raw'),
        module('terrain_geometry', 'terrain.launch.py', terrain_profile='mars_rover1'),
        module('erc_path_planner', 'path_planning.launch.py', use_slam='true',
               autostart='false', guard_output='/competition/velocity_preview'),
    ])
