"""Read-only monitor for agents already running in this ROS domain."""

import os
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    root = Path(__file__).resolve().parents[2]
    paths = [str(root), str(root / 'Supervisor'), os.environ.get('PYTHONPATH', '')]
    return LaunchDescription([
        DeclareLaunchArgument('board', default_value='all'),
        ExecuteProcess(cmd=[sys.executable, '-m', 'Hardware.diagnostics.board_health',
                            '--board', LaunchConfiguration('board')],
                       additional_env={'PYTHONPATH': os.pathsep.join(paths)}, output='screen'),
    ])
