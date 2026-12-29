"""Physical mapping and navigation diagnostics. Motor authority stays with USB manual control."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    shared = Path(__file__).resolve().parents[1] / 'common' / 'autonomy.launch.py'
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(shared)),
                                 launch_arguments={'rover_environment': 'physical'}.items()),
    ])
