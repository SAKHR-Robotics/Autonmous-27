#!/usr/bin/env python3
"""
gazebo.launch.py - Gazebo simulation launch file

This launch file:
1. Builds the MarsRover1 simulation URDF from its CAD export
2. Launches Gazebo Ignition with empty world
3. Launches robot_state_publisher with use_sim_time=true
4. Spawns robot at origin using spawn_entity service

Use this to test the robot in Gazebo simulation.
"""

import os
import runpy
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import re

def launch_setup(context, *args, **kwargs):
    # Retrieve the world launch argument
    world_file = LaunchConfiguration('world').perform(context)
    
    # Get package shares
    pkg_share = FindPackageShare('my_robot_description').find('my_robot_description')
    try:
        from ament_index_python.packages import get_package_share_directory
        pkg_worlds = get_package_share_directory('worlds')
    except Exception:
        pkg_worlds = ''
    
    # Resolve world path
    if os.path.isabs(world_file):
        world_path = world_file
    elif pkg_worlds and os.path.exists(os.path.join(pkg_worlds, 'worlds', world_file)):
        world_path = os.path.join(pkg_worlds, 'worlds', world_file)
    else:
        world_path = os.path.join(pkg_share, 'worlds', world_file)
        
    # Determine the world name inside the SDF/World file
    world_name = "rover_world"
    if "empty" in world_file:
        world_name = "empty"
    elif os.path.exists(world_path):
        try:
            with open(world_path, 'r') as f:
                content = f.read()
                match = re.search(r'<world\s+name=["\']([^"\']+)["\']>', content)
                if match:
                    world_name = match.group(1)
        except Exception as e:
            print(f"[gazebo.launch] Error reading world file: {e}")

    # Set up Gazebo resource paths to find marsyard and rock models
    resource_paths = [
        pkg_share,
        os.path.join(pkg_share, 'worlds'),
        os.path.join(pkg_share, '..'),  # to resolve package://my_robot_description
    ]

    try:
        from ament_index_python.packages import get_package_share_directory
        pkg_worlds = get_package_share_directory('worlds')
        resource_paths.append(os.path.join(pkg_worlds, 'worlds'))
        resource_paths.append(pkg_worlds)
        resource_paths.append(os.path.dirname(pkg_worlds))
        resource_paths.append(os.path.join(pkg_worlds, 'models'))
        resource_paths.append(os.path.join(pkg_worlds, 'models', 'rocks'))
        resource_paths.append(os.path.join(pkg_worlds, 'models', 'aruco'))
    except Exception as e:
        print(f"[gazebo.launch] Share paths resolution: {e}")
    
    # Also add source tree models path as fallback
    workspace_models = os.path.abspath(os.path.join(pkg_share, '..', '..', 'worlds', 'models'))
    if os.path.exists(workspace_models):
        resource_paths.append(workspace_models)
        resource_paths.append(os.path.join(workspace_models, 'rocks'))
        resource_paths.append(os.path.join(workspace_models, 'aruco'))

    ign_existing = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    gz_existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    
    ign_path = os.pathsep.join(resource_paths)
    if ign_existing:
        ign_path = ign_path + os.pathsep + ign_existing
        
    gz_path = os.pathsep.join(resource_paths)
    if gz_existing:
        gz_path = gz_path + os.pathsep + gz_existing
        
    os.environ['IGN_GAZEBO_RESOURCE_PATH'] = ign_path
    os.environ['GZ_SIM_RESOURCE_PATH'] = gz_path

    # Use the checked MarsRover1 CAD URDF and its tested ROS/Gazebo adaptation. The
    # source CAD joints and inertial data are read-only; only the generated
    # simulation description pins steering, normalizes frames, and simplifies
    # collision geometry for the four-wheel skid-steer drive.
    model_share = pkg_share
    model_urdf = os.path.join(model_share, 'urdf', 'MarsRover1.urdf')
    model_builder = runpy.run_path(
        os.path.join(model_share, 'launch', 'mars_rover1_description.py'))
    steering_mode = LaunchConfiguration('steering_mode', default='locked').perform(context)
    robot_description_xml = model_builder['build_description'](
        model_urdf, model_share, model_name='MarsRover1', enable_sensors=True,
        steering_mode=steering_mode)
    gazebo_system_plugin_path = model_builder['gazebo_system_plugin_path']()

    robot_description = {'robot_description': robot_description_xml}
    
    # Robot State Publisher Node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': True}
        ]
    )
    
    # Launch Gazebo directly. The shared ros_gz_sim launcher scans every
    # package in this workspace and currently encounters unrelated stale
    # package-index entries. Clear Snap GTK/GIO variables for the GUI process
    # to avoid loading Snap's incompatible libpthread.
    gazebo_env = [
        'env', '-u', 'GIO_MODULE_DIR', '-u', 'GSETTINGS_SCHEMA_DIR',
        '-u', 'GTK_EXE_PREFIX', '-u', 'GTK_PATH',
        '-u', 'GTK_IM_MODULE_FILE', '-u', 'LOCPATH',
        '-u', 'XDG_DATA_DIRS', '-u', 'XDG_DATA_HOME',
    ]
    gazebo_environment = {
        'GZ_SIM_RESOURCE_PATH': gz_path,
        'GZ_SIM_SYSTEM_PLUGIN_PATH': gazebo_system_plugin_path,
    }
    gazebo_server = ExecuteProcess(
        cmd=[
            *gazebo_env, 'gz', 'sim', '-s', '-r',
            '--headless-rendering', world_path,
        ],
        name='gazebo_server',
        additional_env=gazebo_environment,
        output='screen',
    )
    gazebo_gui = ExecuteProcess(
        cmd=[*gazebo_env, 'gz', 'sim', '-g'],
        name='gazebo_gui',
        condition=IfCondition(LaunchConfiguration('gui')),
        additional_env=gazebo_environment,
        output='screen',
    )
    
    # Spawn Robot Entity
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'MarsRover1',
            '-string', robot_description_xml,
            '-world', world_name,
            '-x', '0.0',
            '-y', '0.0',
            '-z', '1.5'
        ],
        output='screen'
    )
    
    bridge_sim_tf = LaunchConfiguration('bridge_sim_tf').perform(context).lower() in ['true', '1']

    bridge_arguments = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        f'/world/{world_name}/model/MarsRover1/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
        f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
    ]
    bridge_remappings = [
        ('/imu', '/imu/data'),
        (f'/world/{world_name}/model/MarsRover1/joint_state', '/joint_states_gz'),
        (f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/image', '/camera/image_raw'),
        (f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/camera_info', '/camera/camera_info'),
        (f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/depth_image', '/camera/depth/image_raw'),
        (f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/points', '/camera/depth/color/points'),
    ]

    if steering_mode != 'locked':
        bridge_arguments.remove('/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist')
        if steering_mode == 'independent':
            bridge_arguments.remove('/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry')
        for joint_name in model_builder['STEERING_JOINTS'].values():
            topic = f'/mars_rover1/{joint_name}/command'
            bridge_arguments.append(f'{topic}@std_msgs/msg/Float64]gz.msgs.Double')

            if steering_mode == 'coordinated':
                drive_topic = topic.replace('_steering_', '_wheel_')
                bridge_arguments.append(f'{drive_topic}@std_msgs/msg/Float64]gz.msgs.Double')

    if bridge_sim_tf and steering_mode != 'independent':
        bridge_arguments.append(f'/model/MarsRover1/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
        bridge_remappings.append((f'/model/MarsRover1/tf', '/tf'))

    # Bridge between Ignition Gazebo and ROS 2
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=bridge_arguments,
        remappings=bridge_remappings,
        output='screen'
    )
    # Joint state publisher to ensure continuous wheel joints are published to TF
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{
            'use_sim_time': True,
            'source_list': ['/joint_states_gz']
        }],
        output='screen'
    )

    publish_map_tf = LaunchConfiguration('publish_map_tf').perform(context).lower() in ['true', '1']

    # Static transform publisher to bridge map to odom
    # (Only active for standalone teleop when SLAM RTAB-Map is NOT running)
    map_to_odom_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_bridge',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'map',
                   '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    nodes = [
        gazebo_server,
        robot_state_publisher_node,
        joint_state_publisher_node,
        TimerAction(period=3.0, actions=[spawn_entity]),
        bridge,
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_entity,
            on_exit=[gazebo_gui],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo_server,
            on_exit=[Shutdown()],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo_gui,
            on_exit=[Shutdown()],
        )),
    ]
    if publish_map_tf:
        nodes.append(map_to_odom_node)

    if steering_mode == 'coordinated':
        nodes.append(Node(package='my_robot_description', executable='coordinated_drive.py',
                          parameters=[model_builder['drive_parameters'](robot_description_xml)],
                          output='screen', on_exit=Shutdown()))
    return nodes


def generate_launch_description():
    # Declare the world argument
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='empty_with_sensors.sdf',
        description='Name of the world file or path to load (e.g., world1.world or empty_with_sensors.sdf)'
    )
    publish_map_tf_arg = DeclareLaunchArgument(
        'publish_map_tf',
        default_value='false',
        description='Publish static map -> odom transform (set false when SLAM RTAB-Map is active)'
    )
    publish_camera_tf_arg = DeclareLaunchArgument(
        'publish_camera_tf',
        default_value='false',
        description='Deprecated compatibility argument; camera frames are published by robot_state_publisher'
    )
    bridge_sim_tf_arg = DeclareLaunchArgument(
        'bridge_sim_tf',
        default_value='false',
        description='Bridge Gazebo simulation TF to /tf (set false when EKF is publishing odom -> base_link to prevent collisions)'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'steering_mode', default_value='locked', choices=['locked', 'independent', 'coordinated'],
            description='Skid drive, stationary steering checks or coordinated four-wheel drive'
        ),
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Open Gazebo GUI; false runs only the simulation server'
        ),
        world_arg,
        publish_map_tf_arg,
        publish_camera_tf_arg,
        bridge_sim_tf_arg,
        OpaqueFunction(function=launch_setup)
    ])

