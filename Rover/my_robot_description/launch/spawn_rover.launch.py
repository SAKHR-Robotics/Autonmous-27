#!/usr/bin/env python3
"""
spawn_rover.launch.py - Spawns the rover model and sets up bridges

This launch file:
1. Builds the MarsRover1 simulation URDF from its CAD export
2. Launches robot_state_publisher with use_sim_time=true
3. Spawns the robot using spawn_entity (ros_gz_sim create)
4. Configures the ROS-Gazebo parameter bridges
(Assumes Gazebo is already running, e.g. via world1.launch.py)
"""

import os
import runpy
import re
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def launch_setup(context, *args, **kwargs):
    world_arg = LaunchConfiguration('world').perform(context)

    # Get my_robot_description package share directory
    pkg_share = FindPackageShare('my_robot_description').find('my_robot_description')
    
    # Resolve the selected world name rather than silently forcing "marsyard".
    world_name = world_arg
    if world_arg and os.path.isfile(world_arg):
        with open(world_arg, encoding='utf-8') as world_file:
            match = re.search(r'<world\s+name=["\']([^"\']+)["\']>', world_file.read())
            if match:
                world_name = match.group(1)
    elif world_arg == 'empty_with_sensors.sdf':
        world_name = 'empty'
    elif world_arg.endswith(('.sdf', '.world')):
        world_name = os.path.splitext(os.path.basename(world_arg))[0]
    elif not world_arg:
        world_name = 'marsyard'

    # Build the same test-proven MarsRover1 CAD model used by the main Gazebo launch.
    model_share = pkg_share
    model_urdf = os.path.join(model_share, 'urdf', 'MarsRover1.urdf')
    model_builder = runpy.run_path(
        os.path.join(model_share, 'launch', 'mars_rover1_description.py'))
    steering_mode = LaunchConfiguration('steering_mode', default='locked').perform(context)
    robot_description_xml = model_builder['build_description'](
        model_urdf, model_share, model_name='MarsRover1', enable_sensors=True,
        steering_mode=steering_mode)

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
    
    # Spawn just above the ground; the MarsRover1 wheel geometry is about 0.256 m tall.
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
        f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        f'/world/{world_name}/model/MarsRover1/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
    ]
    bridge_remappings = [
        ('/imu', '/imu/data'),
        (f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/image', '/camera/image_raw'),
        (f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/camera_info', '/camera/camera_info'),
        (f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/depth_image', '/camera/depth/image_raw'),
        (f'/world/{world_name}/model/MarsRover1/link/camera_link/sensor/camera/points', '/camera/depth/color/points'),
        (f'/world/{world_name}/model/MarsRover1/joint_state', '/joint_states_gz'),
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

    # Bridge between Gazebo and ROS 2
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
        robot_state_publisher_node,
        joint_state_publisher_node,
        spawn_entity,
        bridge,
    ]
    if publish_map_tf:
        nodes.append(map_to_odom_node)

    if steering_mode == 'coordinated':
        from launch.actions import Shutdown
        nodes.append(Node(package='my_robot_description', executable='coordinated_drive.py',
                          parameters=[model_builder['drive_parameters'](robot_description_xml)],
                          output='screen', on_exit=Shutdown()))
    return nodes

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'steering_mode', default_value='locked', choices=['locked', 'independent', 'coordinated'],
            description='Skid drive, stationary steering checks or coordinated four-wheel drive'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='marsyard',
            description='World name in Gazebo simulation (e.g. marsyard, empty)'
        ),
        DeclareLaunchArgument(
            'publish_map_tf',
            default_value='false',
            description='Publish static map -> odom transform (set false when SLAM RTAB-Map is active)'
        ),
        DeclareLaunchArgument(
            'publish_camera_tf',
            default_value='false',
            description='Deprecated compatibility argument; camera frames are published by robot_state_publisher'
        ),
        DeclareLaunchArgument(
            'bridge_sim_tf',
            default_value='false',
            description='Bridge Gazebo simulation TF to /tf (set false when EKF is publishing odom -> base_link to prevent collisions)'
        ),
        OpaqueFunction(function=launch_setup)
    ])
