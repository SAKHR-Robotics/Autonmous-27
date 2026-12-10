import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def _resolve_world_path(world_name, pkg_worlds):
    if world_name and os.path.isabs(world_name) and os.path.isfile(world_name):
        return world_name

    candidate = os.path.join(pkg_worlds, 'worlds', world_name)
    if os.path.isfile(candidate):
        return candidate

    try:
        pkg_robot = get_package_share_directory('my_robot_description')
        robot_world = os.path.join(pkg_robot, 'worlds', world_name)
        if os.path.isfile(robot_world):
            return robot_world
    except Exception:
        pass

    print(f"[worlds.launch] Error: World file '{world_name}' not found; falling back.")
    for fallback in ('final_world_R&A.world', 'marsyard.world'):
        fb_path = os.path.join(pkg_worlds, 'worlds', fallback)
        if os.path.isfile(fb_path):
            return fb_path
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

    # Source tree fallback (useful when running with symlink/source paths)
    src_models = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'models'))
    if os.path.isdir(src_models):
        resource_paths.extend([
            os.path.dirname(src_models),
            src_models,
            os.path.join(src_models, 'rocks'),
            os.path.join(src_models, 'aruco'),
        ])

    for extra_pkg in ('marsyard', 'roar_simulation', 'rock_generator'):
        try:
            extra_share = get_package_share_directory(extra_pkg)
            if extra_pkg == 'marsyard':
                resource_paths.append(os.path.join(extra_share, 'models'))
            elif extra_pkg == 'rock_generator':
                resource_paths.append(os.path.join(extra_share, 'rocks_ws'))
                resource_paths.append(os.path.dirname(extra_share))
            else:
                resource_paths.append(os.path.dirname(extra_share))
        except Exception:
            pass

    ign_existing = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    gz_existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')

    gz_path = os.pathsep.join(resource_paths)
    if gz_existing:
        gz_path = gz_path + os.pathsep + gz_existing

    ign_path = os.pathsep.join(resource_paths)
    if ign_existing:
        ign_path = ign_path + os.pathsep + ign_existing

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
        description='Name or path of the world file to load'
    )

    return LaunchDescription([
        world_arg,
        OpaqueFunction(function=_launch_gazebo)
    ])
