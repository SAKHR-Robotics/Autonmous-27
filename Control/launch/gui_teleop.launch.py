"""Gazebo and the rover GUI with one manual guard or the simulation supervisor."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _default_gui_dir(control_dir):
    if os.path.isfile('/gui/control_station.py'):
        return '/gui'
    return os.path.abspath(os.path.join(control_dir, '..', '..', '..', 'GUI'))


def setup(context):
    control = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ws_root = os.path.dirname(control)
    gui_dir = LaunchConfiguration('gui_dir').perform(context)
    gui_python = LaunchConfiguration('gui_python').perform(context)
    gui_profile = LaunchConfiguration('gui_profile').perform(context)
    world = LaunchConfiguration('world').perform(context)
    entry = os.path.join(gui_dir, 'control_station.py')
    if not os.path.isfile(entry):
        raise ValueError('gui_dir must contain the existing GUI control_station.py')
    if not os.path.isfile(gui_python):
        raise ValueError('gui_python must point to Python with rclpy and GUI dependencies')
    share = get_package_share_directory('my_robot_description')
    supervised = gui_profile == 'supervised-sim'
    stack = []
    if supervised:
        if os.environ.get('ROS_DOMAIN_ID') != '175':
            raise ValueError('Supervised simulation requires ROS_DOMAIN_ID=175')
        guard = ExecuteProcess(cmd=[sys.executable, '-m', 'rover_supervisor.simulation',
                                    '--ros-args', '-p', 'use_sim_time:=true'],
                               cwd=os.path.join(ws_root, 'Supervisor'), output='screen')
        for package, filename, args in (
            ('rover_slam', 'slam_bringup.launch.py', {'launch_encoder': 'false', 'odom_topic': '/odom'}),
            ('terrain_geometry', 'terrain.launch.py', {'terrain_profile': 'mars_rover1'}),
            ('erc_path_planner', 'path_planning.launch.py',
             {'autostart': 'false', 'guard_output': '/cmd_vel_auto', 'use_slam': 'true'}),
        ):
            path = os.path.join(get_package_share_directory(package), 'launch', filename)
            stack.append(GroupAction(actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path),
                launch_arguments={'use_sim_time': 'true', **args}.items())]))
    else:
        guard = ExecuteProcess(cmd=[sys.executable, os.path.join(control, 'scripts', 'teleop_guard.py')],
                               output='screen')
    gui_cmd = [gui_python, entry]
    if gui_profile == 'gazebo-teleop':
        gui_cmd.append('--gazebo-teleop')
    else:
        gui_cmd.extend(['--rover', '--profile', gui_profile])
    if supervised:
        gui_cmd.append('--auto-connect')
    if world:
        gui_cmd.extend(['--world', world])
    gui = ExecuteProcess(
        cmd=gui_cmd,
        cwd=gui_dir,
        additional_env={'ROVER_WS_DIR': ws_root},
        output='screen',
    )
    is_full_sim = supervised or gui_profile == 'full-sim'
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gazebo.launch.py')),
            launch_arguments={
                'steering_mode': 'locked' if is_full_sim else 'coordinated',
                'world': LaunchConfiguration('world'),
                'publish_map_tf': 'false' if is_full_sim else 'true',
                'bridge_sim_tf': 'false' if is_full_sim else 'true',
                'publish_camera_tf': 'false',
            }.items()),
        RegisterEventHandler(OnProcessExit(target_action=guard,
            on_exit=[EmitEvent(event=Shutdown(reason='Velocity authority exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=gui,
            on_exit=[EmitEvent(event=Shutdown(reason='Rover GUI closed'))])),
        guard, *stack, gui,
    ]


def generate_launch_description():
    # Typical layout: SHAKHR/Autonmous-27/Autonmous_Ws/Control and SHAKHR/GUI (or /gui in Docker).
    control = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    gui_dir = _default_gui_dir(control)
    venv = os.path.join(gui_dir, '.venv', 'bin', 'python')
    return LaunchDescription([
        DeclareLaunchArgument('gui_dir', default_value=gui_dir),
        DeclareLaunchArgument('gui_python', default_value=venv if os.path.isfile(venv) else sys.executable),
        DeclareLaunchArgument('gui_profile', default_value='gazebo-teleop'),
        DeclareLaunchArgument('world', default_value='empty_with_sensors.sdf'),
        OpaqueFunction(function=setup),
    ])
