import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    standalone = LaunchConfiguration('standalone')
    publish_optical_tf = LaunchConfiguration('publish_optical_tf')
    publish_gazebo_optical_tf = LaunchConfiguration('publish_gazebo_optical_tf')

    declare_standalone = DeclareLaunchArgument(
        'standalone',
        default_value='false',
        description='If true, publish base_link->camera_link and base_link->imu_link transforms (use only when robot_state_publisher is NOT running)'
    )

    declare_publish_optical_tf = DeclareLaunchArgument(
        'publish_optical_tf',
        default_value='false',
        description='If true, publish camera optical transforms (use true only if robot_state_publisher is NOT running)'
    )

    return LaunchDescription([
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('publish_gazebo_optical_tf', default_value='false', choices=['true','false'],
            description='Fallback only: current Gazebo robot_state_publisher already owns the sensor child'),
        declare_standalone,
        declare_publish_optical_tf,

        Node(package='tf2_ros', executable='static_transform_publisher',
            parameters=[{'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}],
            name='static_tf_camera_optical_to_gz',
            arguments=['--frame-id','camera_depth_optical_frame',
                       '--child-frame-id','MarsRover1/camera_link/camera'],
            condition=IfCondition(publish_gazebo_optical_tf)),

        # base_link -> camera_link (Only published when standalone=true to avoid colliding with robot_state_publisher)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            parameters=[{'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}],
            name='static_tf_base_to_camera',
            arguments=[
                '--x', '0.2', '--y', '0.0', '--z', '0.3',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', LaunchConfiguration('base_frame'),
                '--child-frame-id', 'camera_link'
            ],
            condition=IfCondition(standalone)
        ),

        # base_link -> imu_link (Only published when standalone=true to avoid colliding with robot_state_publisher)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            parameters=[{'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}],
            name='static_tf_base_to_imu',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.1',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', LaunchConfiguration('base_frame'),
                '--child-frame-id', 'imu_link'
            ],
            condition=IfCondition(standalone)
        ),

        # camera_link -> camera_depth_optical_frame (ROS REP-103 standard Optical Frame rotation)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            parameters=[{'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}],
            name='static_tf_camera_to_optical',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.0',
                '--roll', '-1.57079632679', '--pitch', '0.0', '--yaw', '-1.57079632679',
                '--frame-id', 'camera_link',
                '--child-frame-id', 'camera_depth_optical_frame'
            ],
            condition=IfCondition(publish_optical_tf)
        ),

        # camera_link -> camera_color_optical_frame (ROS REP-103 standard Optical Frame rotation for RGB camera)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            parameters=[{'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}],
            name='static_tf_camera_to_color_optical',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.0',
                '--roll', '-1.57079632679', '--pitch', '0.0', '--yaw', '-1.57079632679',
                '--frame-id', 'camera_link',
                '--child-frame-id', 'camera_color_optical_frame'
            ],
            condition=IfCondition(publish_optical_tf)
        )
    ])


