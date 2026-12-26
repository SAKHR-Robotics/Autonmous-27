"""One ROS launch supervisor per test. Profiles never send a motion goal."""
import os
from pathlib import Path
import sys
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, filename, **args):
    source = Path(get_package_share_directory(package)) / 'launch' / (filename + '.launch.py')
    if not source.is_file():
        raise FileNotFoundError(source)
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(source)), launch_arguments=args.items())])


def session(context):
    profile = LaunchConfiguration('profile').perform(context)
    gui = LaunchConfiguration('gui').perform(context)
    if profile == 'planning':
        return [include('pathplanner_mock_tools', 'mocked_planner', use_rviz=gui)]
    if profile == 'perception':
        return [include('perception_test_tools', 'test_stack', launch_rviz=gui)]
    if profile == 'slam':
        actions = [include('slam_test_tools', 'local_mocked')]
        if gui == 'true':
            actions.append(include('rover_slam', 'rviz', rviz_view='local', use_sim_time='false'))
        return actions

    world = LaunchConfiguration('world').perform(context)
    candidates = [Path(get_package_share_directory(pkg)) / 'worlds' / world
                  for pkg in ('worlds', 'my_robot_description')]
    if not any(path.is_file() for path in candidates):
        raise FileNotFoundError(f'Unknown world {world}. Check the installed worlds and my_robot_description packages')
    standalone = 'true' if profile == 'rover' else 'false'
    sim = include('my_robot_description', 'gazebo', world=world, gui=gui,
                  publish_map_tf=standalone, bridge_sim_tf=standalone)
    if profile == 'rover':
        return [sim, include('my_robot_description', 'rviz_only')] if gui == 'true' else [sim]

    # Keep maps from unrelated worlds separate. Never erase an existing database.
    db = Path.home() / '.ros' / f'rover-test-{uuid4().hex}.db'
    nav = include('erc_path_planner', 'path_planning', use_sim_time='true', launch_rviz=gui)
    gate = ExecuteProcess(cmd=[sys.executable, os.path.join(os.path.dirname(__file__), 'wait_for_inputs.py')],
                          output='screen')

    def start_navigation(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError('Navigation withheld. Check the missing input list above.')
        return [nav]

    return [sim,
            include('rover_slam', 'slam_bringup', use_sim_time='true', database_path=str(db)),
            include('perception_bringup', 'perception', use_sim_time='true'),
            RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=start_navigation)),
            gate]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', choices=['rover', 'slam', 'perception', 'planning', 'full']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('world', default_value='empty_with_sensors.sdf'),
        OpaqueFunction(function=session),
    ])
