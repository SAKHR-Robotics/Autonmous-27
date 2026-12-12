#!/usr/bin/env python3
"""
gazebo_with_teleop.launch.py - Launches Gazebo simulation with MarsRover1,
optional teleop timeout guard, and the new PySide6 Control Station GUI.
"""

import os
import shutil
import subprocess
import sys

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare


def _find_gui_dir():
    env_dir = os.environ.get('ROVER_GUI_DIR', '').strip()
    if env_dir and os.path.isfile(os.path.join(env_dir, 'control_station.py')):
        return os.path.abspath(env_dir)

    candidates = ['/gui']
    here = os.path.abspath(__file__)
    cur = os.path.dirname(here)
    for _ in range(7):
        candidates.append(os.path.join(cur, 'GUI'))
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent

    for cand in candidates:
        if os.path.isfile(os.path.join(cand, 'control_station.py')):
            return os.path.abspath(cand)
    return os.path.abspath(os.path.join(os.path.dirname(here), '..', '..', '..', '..', '..', 'GUI'))


def _find_workspace_root():
    env_ws = os.environ.get('ROVER_WS_DIR', '').strip()
    if env_ws and os.path.isdir(os.path.join(env_ws, 'Control')):
        return os.path.abspath(env_ws)

    cur = os.path.dirname(os.path.abspath(__file__))
    for _ in range(7):
        if os.path.isfile(os.path.join(cur, 'Control', 'scripts', 'teleop_guard.py')):
            return cur
        if os.path.isfile(os.path.join(cur, 'Autonmous_Ws', 'Control', 'scripts', 'teleop_guard.py')):
            return os.path.join(cur, 'Autonmous_Ws')
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent

    if os.path.isfile('/workspace/Control/scripts/teleop_guard.py'):
        return '/workspace'
    return ''


def _can_import(python_exe, modules):
    if not python_exe or not (os.path.isfile(python_exe) or shutil.which(python_exe)):
        return False
    try:
        res = subprocess.run(
            [python_exe, '-c', f'import {", ".join(modules)}'],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=5,
            check=False,
        )
        return res.returncode == 0
    except Exception:
        return False


def _find_gui_python(gui_dir):
    env_py = os.environ.get('ROVER_GUI_PYTHON', '').strip()
    if env_py and os.path.isfile(env_py):
        return env_py

    venv_py = os.path.join(gui_dir, '.venv', 'bin', 'python')
    for cand in ('/usr/bin/python3', sys.executable, venv_py):
        if _can_import(cand, ('PySide6', 'rclpy')):
            return cand
    for cand in (venv_py, '/usr/bin/python3', sys.executable):
        if _can_import(cand, ('PySide6',)):
            return cand
    return venv_py if os.path.isfile(venv_py) else sys.executable


def _launch_setup(context):
    pkg_share = FindPackageShare('my_robot_description').find('my_robot_description')
    world = LaunchConfiguration('world').perform(context)
    gui_dir = LaunchConfiguration('gui_dir').perform(context) or _find_gui_dir()
    gui_python = LaunchConfiguration('gui_python').perform(context) or _find_gui_python(gui_dir)
    gui_profile = LaunchConfiguration('gui_profile').perform(context)
    use_guard = LaunchConfiguration('use_teleop_guard').perform(context).lower() in ('true', '1')
    auto_connect = LaunchConfiguration('auto_connect').perform(context).lower() in ('true', '1')

    entry = os.path.join(gui_dir, 'control_station.py')
    if not os.path.isfile(entry):
        raise ValueError(f'gui_dir must contain control_station.py (got: {gui_dir})')

    gazebo_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_share, 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={
            'steering_mode': 'locked' if gui_profile == 'full-sim' else 'coordinated',
            'world': LaunchConfiguration('world'),
            'publish_map_tf': LaunchConfiguration('publish_map_tf'),
            'publish_camera_tf': LaunchConfiguration('publish_camera_tf'),
            'bridge_sim_tf': LaunchConfiguration('bridge_sim_tf'),
        }.items()
    )

    actions = [gazebo_sim]

    ws_root = _find_workspace_root()
    guard_script = os.path.join(ws_root, 'Control', 'scripts', 'teleop_guard.py') if ws_root else ''
    if use_guard and os.path.isfile(guard_script):
        guard = ExecuteProcess(cmd=[sys.executable, guard_script], output='screen')
        actions.append(guard)
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=guard,
            on_exit=[EmitEvent(event=Shutdown(reason='Teleop guard exited'))],
        )))

    gui_cmd = [gui_python, entry]
    if gui_profile == 'gazebo-teleop':
        gui_cmd.append('--gazebo-teleop')
    else:
        gui_cmd.extend(['--rover', '--profile', gui_profile])
    if world:
        gui_cmd.extend(['--world', world])
    if auto_connect:
        gui_cmd.append('--auto-connect')

    gui_env = {'ROVER_WS_DIR': ws_root} if ws_root else {}
    gui_proc = ExecuteProcess(
        cmd=gui_cmd,
        cwd=gui_dir,
        additional_env=gui_env,
        output='screen',
    )
    actions.append(gui_proc)
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=gui_proc,
        on_exit=[EmitEvent(event=Shutdown(reason='Rover Control Station GUI closed'))],
    )))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='final_world_R&A.world',
            description='World file or path to load in simulation'
        ),
        DeclareLaunchArgument(
            'publish_map_tf',
            default_value='true',
            description='Publish static map -> odom transform for standalone teleop visualization'
        ),
        DeclareLaunchArgument(
            'publish_camera_tf',
            default_value='false',
            description='Deprecated compatibility argument; camera frames come from robot_state_publisher'
        ),
        DeclareLaunchArgument(
            'bridge_sim_tf',
            default_value='true',
            description='Bridge Gazebo simulation TF for standalone teleop visualization'
        ),
        DeclareLaunchArgument(
            'gui_dir',
            default_value='',
            description='Path to GUI directory containing control_station.py (auto-detected if empty)'
        ),
        DeclareLaunchArgument(
            'gui_python',
            default_value='',
            description='Python interpreter with PySide6 and rclpy (auto-detected if empty)'
        ),
        DeclareLaunchArgument(
            'gui_profile',
            default_value='gazebo-teleop',
            description='Control Station GUI profile: gazebo-teleop or full-sim'
        ),
        DeclareLaunchArgument(
            'use_teleop_guard',
            default_value='true',
            description='Run Control/scripts/teleop_guard.py (/cmd_vel_manual -> /cmd_vel)'
        ),
        DeclareLaunchArgument(
            'auto_connect',
            default_value='false',
            description='Connect GUI ROS 2 telemetry automatically on startup (stays disarmed)'
        ),
        OpaqueFunction(function=_launch_setup),
    ])
