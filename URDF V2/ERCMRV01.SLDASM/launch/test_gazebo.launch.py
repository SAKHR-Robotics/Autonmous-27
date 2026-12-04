#!/usr/bin/env python3
"""Run the URDF V2 CAD model in Gazebo Harmonic for a skid-steer test.

The source URDF is not altered at launch time. This test-only model pins the
steering pivots at zero and replaces detailed collision meshes with simple
wheel cylinders so the CAD visuals can be tested with Gazebo physics.
"""

import os
import glob
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


PACKAGE_NAME = 'ercmrv01_v2_sim'
MODEL_NAME = 'ercmrv01_v2_test'


def _child(parent, tag, **attributes):
    return ET.SubElement(parent, tag, attributes)


def gazebo_system_plugin_path():
    paths = [
        os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
        os.environ.get('LD_LIBRARY_PATH', ''),
    ]
    for lib_dir in os.environ.get('LD_LIBRARY_PATH', '').split(os.pathsep):
        if lib_dir:
            paths.extend(glob.glob(os.path.join(lib_dir, 'gz-sim-*', 'plugins')))
    return os.pathsep.join(filter(None, paths))


def build_test_description(
        urdf_path, package_share, model_name=MODEL_NAME, enable_sensors=False):
    tree = ET.parse(urdf_path)
    robot = tree.getroot()
    robot.set('name', model_name)

    # Normalize CAD component names to the frame names already consumed by
    # robot_state_publisher, the sensor bridges, and the SLAM stack.
    link_names = {'Camera': 'camera_link', 'IMU': 'imu_link'}
    for link in robot.findall('link'):
        if link.get('name') in link_names:
            link.set('name', link_names[link.get('name')])
    for joint in robot.findall('joint'):
        for endpoint in ('parent', 'child'):
            element = joint.find(endpoint)
            if element is not None and element.get('link') in link_names:
                element.set('link', link_names[element.get('link')])

    # The CAD exporter provides the IMU's measured mass but zero inertia.
    # Use a box-inertia approximation from the exported IMU mesh bounds only
    # in the generated simulation model; leave the source CAD URDF unchanged.
    imu_link = robot.find("link[@name='imu_link']")
    if imu_link is not None:
        inertia = imu_link.find('inertial/inertia')
        if inertia is not None and all(
                float(inertia.get(moment, '0')) == 0.0
                for moment in ('ixx', 'iyy', 'izz')):
            for moment, value in {
                'ixx': '3.58e-8', 'iyy': '6.09e-8', 'izz': '9.37e-8',
                'ixy': '0', 'ixz': '0', 'iyz': '0',
            }.items():
                inertia.set(moment, value)

    # Gazebo converts package:// URIs to model:// URIs. Use installed absolute
    # mesh paths in this in-memory test description to avoid resource lookup
    # ambiguity; the checked-in CAD URDF retains portable package:// URIs.
    mesh_prefix = f'package://{PACKAGE_NAME}/meshes/'
    for mesh in robot.findall('.//mesh'):
        filename = mesh.get('filename', '')
        if filename.startswith(mesh_prefix):
            mesh_name = filename[len(mesh_prefix):]
            sim_mesh = os.path.join(package_share, 'meshes', 'sim', mesh_name)
            mesh_path = sim_mesh if os.path.isfile(sim_mesh) else os.path.join(
                package_share, 'meshes', mesh_name)
            mesh.set('filename', mesh_path)

    # Normalize wheel names for the existing encoder-to-odometry converter.
    wheel_joint_names = {
        'Joint2': 'left_front_wheel_joint',
        'Joint4': 'left_rear_wheel_joint',
        'Joint6': 'right_rear_wheel_joint',
        'Joint8': 'right_front_wheel_joint',
    }
    for joint in robot.findall('joint'):
        if joint.get('name') in wheel_joint_names:
            joint.set('name', wheel_joint_names[joint.get('name')])
            axis = joint.find('axis')
            if axis is not None:
                # The CAD positive spin convention drives the contact patch
                # opposite REP-103 forward in Gazebo's DiffDrive system.
                # Reverse only the generated simulation axis, not the CAD URDF.
                axis.set('xyz', '-1 0 0')

    # Add a ROS base frame. The camera and front wheel pair identify CAD -Y
    # as forward; rotate that direction to ROS +X without changing CAD data.
    ET.SubElement(robot, 'link', {'name': 'base_link'})
    adapter = ET.SubElement(robot, 'joint', {
        'name': 'base_link_to_rover',
        'type': 'fixed',
    })
    _child(adapter, 'parent', link='base_link')
    _child(adapter, 'child', link='Rover')
    _child(adapter, 'origin', xyz='0 0 0', rpy='0 0 1.57079632679')

    # Wheel mesh bounds and exported wheel centers put the lowest tire contact
    # about 0.446 m below the CAD root in this fixed-steering test model.
    ET.SubElement(robot, 'link', {'name': 'base_footprint'})
    footprint_joint = ET.SubElement(robot, 'joint', {
        'name': 'base_footprint_joint', 'type': 'fixed'})
    _child(footprint_joint, 'parent', link='base_link')
    _child(footprint_joint, 'child', link='base_footprint')
    _child(footprint_joint, 'origin', xyz='0 0 -0.446', rpy='0 0 0')

    # The existing GUI publishes cmd_vel only. Hold CAD steering at neutral
    # in this temporary Gazebo model; retain the revolute joints in the source.
    steering_joints = {'Joint1', 'Joint3', 'Joint5', 'Joint7'}
    for joint in robot.findall('joint'):
        if joint.get('name') in steering_joints:
            joint.set('type', 'fixed')
            for element in list(joint):
                if element.tag in {'axis', 'limit'}:
                    joint.remove(element)

    # Avoid dynamic concave STL collisions. Add a conservative chassis box
    # and cylinders matching the exported wheel bounds (~256 mm diameter,
    # 122 mm width). Keep CAD visuals and source collision meshes untouched.
    wheel_x_centers = {
        'Tire1': -0.055763,
        'Tire2': -0.055763,
        'Tire3': 0.055763,
        'Tire4': 0.055763,
    }
    for link in robot.findall('link'):
        name = link.get('name')
        for collision in list(link.findall('collision')):
            link.remove(collision)
        if name == 'Rover':
            collision = ET.SubElement(link, 'collision')
            _child(collision, 'origin', xyz='0 0 -0.075', rpy='0 0 0')
            geometry = ET.SubElement(collision, 'geometry')
            _child(geometry, 'box', size='0.6 0.48 0.15')
        elif name in wheel_x_centers:
            collision = ET.SubElement(link, 'collision')
            _child(collision, 'origin',
                   xyz=f'{wheel_x_centers[name]} 0 0',
                   rpy='0 1.57079632679 0')
            geometry = ET.SubElement(collision, 'geometry')
            _child(geometry, 'cylinder', radius='0.128', length='0.122')

    # Gazebo Harmonic differential-drive plugin. The lateral track is the
    # CAD X spacing between tire centers; front/rear spacing follows CAD Y.
    gazebo = ET.SubElement(robot, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', {
        'filename': 'gz-sim-diff-drive-system',
        'name': 'gz::sim::systems::DiffDrive',
    })
    for joint_name in ('left_front_wheel_joint', 'left_rear_wheel_joint'):
        _child(plugin, 'left_joint').text = joint_name
    for joint_name in ('right_rear_wheel_joint', 'right_front_wheel_joint'):
        _child(plugin, 'right_joint').text = joint_name
    _child(plugin, 'wheel_separation').text = '0.71044'
    _child(plugin, 'wheel_radius').text = '0.128'
    _child(plugin, 'max_wheel_torque').text = '100'
    _child(plugin, 'odom_publish_frequency').text = '50'
    _child(plugin, 'topic').text = '/cmd_vel'
    _child(plugin, 'odom_topic').text = '/odom'
    _child(plugin, 'tf_topic').text = f'/model/{model_name}/tf'
    _child(plugin, 'frame_id').text = 'odom'
    _child(plugin, 'child_frame_id').text = 'base_link'

    ET.SubElement(gazebo, 'plugin', {
        'filename': 'gz-sim-joint-state-publisher-system',
        'name': 'gz::sim::systems::JointStatePublisher',
    })

    # Preserve sensor links as named SDF links so Gazebo topics and ROS TF
    # retain camera_link / imu_link rather than generated fixed-joint names.
    for joint_name in ('Joint9', 'Joint10'):
        preserve = ET.SubElement(robot, 'gazebo', {'reference': joint_name})
        _child(preserve, 'preserveFixedJoint').text = 'true'

    if enable_sensors:
        # REP-103 camera optical frames and Gazebo's camera sensor frame.
        ET.SubElement(robot, 'link', {'name': 'my_robot/camera_link/camera'})
        camera_frame_joint = ET.SubElement(robot, 'joint', {
            'name': 'camera_gazebo_frame_joint', 'type': 'fixed'})
        _child(camera_frame_joint, 'parent', link='camera_link')
        _child(camera_frame_joint, 'child', link='my_robot/camera_link/camera')
        _child(camera_frame_joint, 'origin', xyz='0 0 0',
               rpy='0 0 1.57079632679')
        for color in ('depth', 'color'):
            frame_name = f'camera_{color}_optical_frame'
            ET.SubElement(robot, 'link', {'name': frame_name})
            optical_joint = ET.SubElement(robot, 'joint', {
                'name': f'{frame_name}_joint', 'type': 'fixed'})
            _child(optical_joint, 'parent', link='my_robot/camera_link/camera')
            _child(optical_joint, 'child', link=frame_name)
            _child(optical_joint, 'origin', xyz='0 0 0',
                   rpy='-1.57079632679 0 -1.57079632679')

        camera_gazebo = ET.SubElement(robot, 'gazebo', {'reference': 'camera_link'})
        camera = ET.SubElement(camera_gazebo, 'sensor', {
            'name': 'camera', 'type': 'rgbd'})
        _child(camera, 'gz_frame_id').text = 'my_robot/camera_link/camera'
        _child(camera, 'pose').text = '0 0 0 0 0 1.57079632679'
        _child(camera, 'always_on').text = '1'
        _child(camera, 'update_rate').text = '30'
        _child(camera, 'visualize').text = 'true'
        camera_data = ET.SubElement(camera, 'camera', {'name': 'camera'})
        _child(camera_data, 'horizontal_fov').text = '1.5008'
        image = ET.SubElement(camera_data, 'image')
        _child(image, 'width').text = '640'
        _child(image, 'height').text = '480'
        _child(image, 'format').text = 'R8G8B8'
        clip = ET.SubElement(camera_data, 'clip')
        _child(clip, 'near').text = '0.1'
        _child(clip, 'far').text = '10.0'
        noise = ET.SubElement(camera_data, 'noise')
        _child(noise, 'type').text = 'gaussian'
        _child(noise, 'mean').text = '0.0'
        _child(noise, 'stddev').text = '0.007'

        imu_gazebo = ET.SubElement(robot, 'gazebo', {'reference': 'imu_link'})
        imu = ET.SubElement(imu_gazebo, 'sensor', {
            'name': 'imu_sensor', 'type': 'imu'})
        _child(imu, 'gz_frame_id').text = 'imu_link'
        _child(imu, 'always_on').text = '1'
        _child(imu, 'update_rate').text = '100'
        _child(imu, 'topic').text = '/imu'
        ET.SubElement(imu, 'imu')
        imu_system = ET.SubElement(robot, 'gazebo')
        ET.SubElement(imu_system, 'plugin', {
            'filename': 'gz-sim-imu-system',
            'name': 'gz::sim::systems::Imu',
        })

    for tire_name in wheel_x_centers:
        tire_gazebo = ET.SubElement(robot, 'gazebo', {'reference': tire_name})
        _child(tire_gazebo, 'mu1').text = '1.0'
        _child(tire_gazebo, 'mu2').text = '1.0'

    return ET.tostring(robot, encoding='unicode')


def generate_launch_description():
    package_share = get_package_share_directory(PACKAGE_NAME)
    urdf_path = os.path.join(
        package_share, 'urdf', 'ERCMRV01.SLDASM.urdf')
    robot_description = build_test_description(urdf_path, package_share)
    gazebo_resource_path = os.pathsep.join(filter(None, [
        package_share,
        os.path.dirname(package_share),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    ]))

    # Start Gazebo directly. The shared ros_gz_sim launcher scans every
    # package in this workspace; bypassing that scan avoids unrelated broken
    # package-index entries while still using the installed Harmonic binary.
    # VS Code's Snap GTK/GIO variables can also inject Snap's incompatible
    # libpthread into Gazebo GUI, so remove those only for the Gazebo process.
    gazebo = ExecuteProcess(
        cmd=[
            'env', '-u', 'GIO_MODULE_DIR', '-u', 'GSETTINGS_SCHEMA_DIR',
            '-u', 'GTK_EXE_PREFIX', '-u', 'GTK_PATH',
            '-u', 'GTK_IM_MODULE_FILE', '-u', 'LOCPATH',
            '-u', 'XDG_DATA_DIRS', '-u', 'XDG_DATA_HOME',
            'gz', 'sim', '-r', 'empty.sdf',
        ],
        additional_env={
            'GZ_SIM_RESOURCE_PATH': gazebo_resource_path,
            'GZ_SIM_SYSTEM_PLUGIN_PATH': gazebo_system_plugin_path(),
        },
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', MODEL_NAME,
            '-string', robot_description,
            '-world', 'empty',
            '-z', '1.5',
        ],
        output='screen',
    )
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        output='screen',
    )
    return LaunchDescription([
        gazebo,
        bridge,
        TimerAction(period=3.0, actions=[spawn]),
    ])
