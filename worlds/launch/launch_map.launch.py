import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def _resolve_world_path(world_name, pkg_worlds):
    if os.path.basename(world_name) != world_name:
        raise ValueError('Select a filename from the worlds package')
    candidate = os.path.join(pkg_worlds, 'worlds', world_name)
    if not os.path.isfile(candidate):
        raise FileNotFoundError(candidate)
    return candidate


def _launch_gazebo(context, *args, **kwargs):
    world_name = LaunchConfiguration('world').perform(context)
    pkg_worlds = get_package_share_directory('worlds')
    world_path = _resolve_world_path(world_name, pkg_worlds)

    # Construct resource paths for Gazebo to find models (model://)
    resource_paths = [
        pkg_worlds,
        os.path.dirname(pkg_worlds),
        os.path.join(pkg_worlds, 'worlds'),
        os.path.join(pkg_worlds, 'models'),
        os.path.join(pkg_worlds, 'models', 'rocks'),
        os.path.join(pkg_worlds, 'models', 'aruco'),
    ]

    # Keep the Mars Yard independent of other workspaces and Gazebo caches.
    gz_path = ign_path = os.pathsep.join(resource_paths)

    ros_distro = os.environ.get('ROS_DISTRO', 'jazzy')
    system_plugin_paths = [f'/opt/ros/{ros_distro}/lib']
    for var in ('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', 'GZ_SIM_SYSTEM_PLUGIN_PATH'):
        val = os.environ.get(var, '')
        if val:
            system_plugin_paths.append(val)
    system_plugin_path = os.pathsep.join(system_plugin_paths)

    clock_msg_type = 'ignition.msgs.Clock' if ros_distro == 'humble' else 'gz.msgs.Clock'
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=[f'/clock@rosgraph_msgs/msg/Clock[{clock_msg_type}'],
        output='screen'
    )

    os.environ['IGN_GAZEBO_RESOURCE_PATH'] = ign_path
    os.environ['GZ_SIM_RESOURCE_PATH'] = gz_path
    os.environ['IGN_GAZEBO_SYSTEM_PLUGIN_PATH'] = system_plugin_path
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = system_plugin_path

    # Launch Gazebo directly (clearing Snap GTK/GIO variables like gazebo.launch.py)
    # to avoid unrelated stale package-index issues in ros_gz_sim's wrapper.
    gazebo_env = [
        'env', '-u', 'GIO_MODULE_DIR', '-u', 'GSETTINGS_SCHEMA_DIR',
        '-u', 'GTK_EXE_PREFIX', '-u', 'GTK_PATH',
        '-u', 'GTK_IM_MODULE_FILE', '-u', 'LOCPATH',
        '-u', 'XDG_DATA_DIRS', '-u', 'XDG_DATA_HOME',
    ]
    gazebo_environment = {
        'GZ_SIM_RESOURCE_PATH': gz_path,
        'IGN_GAZEBO_RESOURCE_PATH': ign_path,
        'GZ_SIM_SYSTEM_PLUGIN_PATH': system_plugin_path,
        'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': system_plugin_path,
    }
    gazebo_process = ExecuteProcess(
        cmd=[*gazebo_env, 'gz', 'sim', '-r', world_path],
        name='gazebo_sim',
        additional_env=gazebo_environment,
        output='screen',
    )

    return [
        gazebo_process,
        clock_bridge,
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo_process,
            on_exit=[Shutdown()],
        )),
    ]


def generate_launch_description():
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='final_world_R&A.world',
        description='Filename in the worlds package'
    )

    return LaunchDescription([
        world_arg,
        OpaqueFunction(function=_launch_gazebo)
    ])
