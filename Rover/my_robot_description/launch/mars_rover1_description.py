#!/usr/bin/env python3
"""Build the MarsRover1 Gazebo description from its CAD export.

The source URDF is not altered. Simulation levels the wheel mounts, simplifies
collisions, and selects skid drive, independent steering or coordinated drive.
"""

import os
import glob
from pathlib import Path
import xml.etree.ElementTree as ET


PACKAGE_NAME = 'my_robot_description'
MODEL_NAME = 'MarsRover1'
WHEEL_RADIUS = 0.128

# CAD steering/drive pairs, ordered FL, RL, RR, FR.
WHEEL_JOINT_PAIRS = (('Joint1', 'Joint2'), ('Joint3', 'Joint4'),
                     ('Joint5', 'Joint6'), ('Joint7', 'Joint8'))
STEERING_JOINTS = {
    'Joint1': 'left_front_steering_joint',
    'Joint3': 'left_rear_steering_joint',
    'Joint5': 'right_rear_steering_joint',
    'Joint7': 'right_front_steering_joint',
}
# Independent side rocker pivot joints in the CAD Rover frame.
# CAD +X is ROS +Y (left side); CAD -X is ROS -Y (right side).
ROCKER_SPECS = {
    'left_rocker': {
        'joint': 'left_rocker_joint',
        'link': 'LeftRocker',
        'mesh': 'sim/LeftRocker.STL',
        'origin': (0.290, 0.0, -0.045),
        'com': (0.030, 0.0, 0.0),
        'steering_joints': ('Joint1', 'Joint3'),
    },
    'right_rocker': {
        'joint': 'right_rocker_joint',
        'link': 'RightRocker',
        'mesh': 'sim/RightRocker.STL',
        'origin': (-0.290, 0.0, -0.045),
        'com': (-0.030, 0.0, 0.0),
        'steering_joints': ('Joint5', 'Joint7'),
    },
}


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


def optical_bridge_options(world_name):
    """Only registered images and calibration use the optical header override."""
    camera = f'/world/{world_name}/model/{MODEL_NAME}/link/camera_link/sensor/camera'
    return {
        'package': 'ros_gz_bridge',
        'executable': 'parameter_bridge',
        'name': 'mars_rover1_optical_bridge',
        'arguments': [
            f'{camera}/image@sensor_msgs/msg/Image[gz.msgs.Image',
            f'{camera}/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            f'{camera}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        'remappings': [
            (f'{camera}/image', '/camera/image_raw'),
            (f'{camera}/depth_image', '/camera/depth/image_raw'),
            (f'{camera}/camera_info', '/camera/camera_info'),
        ],
        'parameters': [{'override_frame_id': 'camera_color_optical_frame'}],
        'output': 'screen',
    }


def build_description(
        urdf_path, package_share, model_name=MODEL_NAME, enable_sensors=True,
        steering_mode='locked', enable_rocker=True):
    if steering_mode not in ('locked', 'independent', 'coordinated', 'per_wheel'):
        raise ValueError(
            'steering_mode must be locked, independent, coordinated or per_wheel')
    tree = ET.parse(urdf_path)
    robot = tree.getroot()
    robot.set('name', model_name)

    # The exported wheel mounting heights differ by about 35 mm. Level the
    # complete steering/wheel assemblies in the generated model, retaining
    # their average axle height and all source CAD data. These exported origins
    # rotate only about Z, so their vertical translations add directly.
    axle_heights = []
    for steering_name, drive_name in WHEEL_JOINT_PAIRS:
        steering = robot.find(f"joint[@name='{steering_name}']/origin")
        drive = robot.find(f"joint[@name='{drive_name}']/origin")
        axle_heights.append(float(steering.get('xyz').split()[2]) +
                            float(drive.get('xyz').split()[2]))
    axle_height = sum(axle_heights) / len(axle_heights)
    for steering_name, drive_name in WHEEL_JOINT_PAIRS:
        steering = robot.find(f"joint[@name='{steering_name}']/origin")
        drive = robot.find(f"joint[@name='{drive_name}']/origin")
        xyz = steering.get('xyz').split()
        xyz[2] = f"{axle_height - float(drive.get('xyz').split()[2]):.9f}"
        steering.set('xyz', ' '.join(xyz))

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
            # Both Gazebo and RViz resource_retriever accept file URIs.
            mesh.set('filename', Path(mesh_path).absolute().as_uri())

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

    # Match the ground frame to the leveled cylindrical tire collisions.
    ET.SubElement(robot, 'link', {'name': 'base_footprint'})
    footprint_joint = ET.SubElement(robot, 'joint', {
        'name': 'base_footprint_joint', 'type': 'fixed'})
    _child(footprint_joint, 'parent', link='base_link')
    _child(footprint_joint, 'child', link='base_footprint')
    _child(footprint_joint, 'origin',
           xyz=f'0 0 {axle_height - WHEEL_RADIUS:.9f}', rpy='0 0 0')

    # Keep the existing skid-steer profile, or restore the CAD pivots for
    # individual position-control checks. Positive simulation angles turn left
    # around ROS +Z; the CAD axes and limits remain unchanged on disk.
    for joint in robot.findall('joint'):
        if joint.get('name') in STEERING_JOINTS:
            if steering_mode == 'locked':
                joint.set('type', 'fixed')
                for element in list(joint):
                    if element.tag in {'axis', 'limit'}:
                        joint.remove(element)
            else:
                joint.set('name', STEERING_JOINTS[joint.get('name')])
                joint.find('axis').set('xyz', '0 0 1')
                _child(joint, 'dynamics', damping='1.0', friction='0.1')

    # Optionally split the two side rocker arms out of Rover_chassis.STL so each
    # side pivots independently around its lateral axle (CAD X = ROS Y).
    if enable_rocker:
        chassis_mesh = Path(package_share) / 'meshes' / 'sim' / 'Rover_chassis.STL'
        left_mesh = Path(package_share) / 'meshes' / 'sim' / 'LeftRocker.STL'
        right_mesh = Path(package_share) / 'meshes' / 'sim' / 'RightRocker.STL'
        if chassis_mesh.is_file() and left_mesh.is_file() and right_mesh.is_file():
            rover_link = robot.find("link[@name='Rover']")
            rover_mesh_el = rover_link.find('.//visual/geometry/mesh')
            if rover_mesh_el is not None:
                rover_mesh_el.set('filename', chassis_mesh.absolute().as_uri())
            rover_mass = rover_link.find('inertial/mass')
            if rover_mass is not None:
                rover_mass.set('value', '22.0')

            steering_lookup = {}
            for joint in robot.findall('joint'):
                steering_lookup[joint.get('name')] = joint
            cad_to_joint = {}
            for cad_name in STEERING_JOINTS:
                mapped = cad_name if steering_mode == 'locked' else STEERING_JOINTS[cad_name]
                cad_to_joint[cad_name] = steering_lookup[mapped]

            for spec in ROCKER_SPECS.values():
                ox, oy, oz = spec['origin']
                cx, cy, cz = spec['com']
                rocker_link = ET.SubElement(robot, 'link', {'name': spec['link']})
                inertial = _child(rocker_link, 'inertial')
                _child(inertial, 'origin', xyz=f'{cx} {cy} {cz}', rpy='0 0 0')
                _child(inertial, 'mass', value='2.0')
                _child(inertial, 'inertia',
                       ixx='0.1215', ixy='0', ixz='0',
                       iyy='0.0027', iyz='0', izz='0.1221')
                visual = _child(rocker_link, 'visual')
                _child(visual, 'origin', xyz='0 0 0', rpy='0 0 0')
                geometry = _child(visual, 'geometry')
                _child(geometry, 'mesh',
                       filename=(Path(package_share) / 'meshes' / spec['mesh']).absolute().as_uri())
                material = _child(visual, 'material', name='')
                _child(material, 'color', rgba='0.75294 0.75294 0.75294 1')

                rocker_joint = ET.SubElement(robot, 'joint', {
                    'name': spec['joint'],
                    'type': 'revolute',
                })
                _child(rocker_joint, 'parent', link='Rover')
                _child(rocker_joint, 'child', link=spec['link'])
                _child(rocker_joint, 'origin', xyz=f'{ox} {oy} {oz}', rpy='0 0 0')
                _child(rocker_joint, 'axis', xyz='1 0 0')
                _child(rocker_joint, 'limit',
                       lower='-0.45', upper='0.45', effort='50', velocity='2.0')
                _child(rocker_joint, 'dynamics', damping='5.0', friction='0.2')

                # Add mild restoring stiffness so the chassis stays level on flat
                # ground while allowing each side to articulate independently over rocks.
                # springReference compensates the rear-heavy chassis CoM (y=+0.065 m).
                rocker_gz = ET.SubElement(robot, 'gazebo', {'reference': spec['joint']})
                _child(rocker_gz, 'springReference').text = '-0.175'
                _child(rocker_gz, 'springStiffness').text = '40.0'

                # Reparent the corner steering pivots onto this side's rocker arm.
                for cad_name in spec['steering_joints']:
                    sj = cad_to_joint[cad_name]
                    sj.find('parent').set('link', spec['link'])
                    origin_el = sj.find('origin')
                    sx, sy, sz = map(float, origin_el.get('xyz').split())
                    origin_el.set('xyz', f'{sx - ox:.9f} {sy - oy:.9f} {sz - oz:.9f}')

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
            _child(geometry, 'box', size='0.50 0.48 0.15')
        elif name in wheel_x_centers:
            collision = ET.SubElement(link, 'collision')
            _child(collision, 'origin',
                   xyz=f'{wheel_x_centers[name]} 0 0',
                   rpy='0 1.57079632679 0')
            geometry = ET.SubElement(collision, 'geometry')
            _child(geometry, 'cylinder', radius=str(WHEEL_RADIUS), length='0.122')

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

    if steering_mode != 'locked':
        # Differential-drive odometry/control is invalid with freely steering
        # wheels. Coordinated and per_wheel modes add per-wheel propulsion and pose feedback.
        gazebo.remove(plugin)
        for joint_name in STEERING_JOINTS.values():
            steering = ET.SubElement(gazebo, 'plugin', {
                'filename': 'gz-sim-joint-position-controller-system',
                'name': 'gz::sim::systems::JointPositionController',
            })
            _child(steering, 'joint_name').text = joint_name
            _child(steering, 'topic').text = f'/mars_rover1/{joint_name}/command'
            for key, value in {
                'p_gain': '300', 'i_gain': '50', 'd_gain': '10',
                'i_max': '10', 'i_min': '-10',
                'cmd_max': '30', 'cmd_min': '-30', 'initial_position': '0',
            }.items():
                _child(steering, key).text = value

    if steering_mode in ('coordinated', 'per_wheel'):
        for name in STEERING_JOINTS.values():
            drive_name = name.replace('_steering_', '_wheel_')
            motor = _child(gazebo, 'plugin', filename='gz-sim-joint-controller-system',
                           name='gz::sim::systems::JointController')
            _child(motor, 'joint_name').text = drive_name
            _child(motor, 'topic').text = f'/mars_rover1/{drive_name}/command'
        # Simulation pose feedback only. Differential wheel odometry cannot
        # represent four independently oriented wheels.
        odom = _child(gazebo, 'plugin', filename='gz-sim-odometry-publisher-system',
                      name='gz::sim::systems::OdometryPublisher')
        for key, value in {'odom_topic': '/odom', 'tf_topic': f'/model/{model_name}/tf',
                           'odom_frame': 'odom', 'robot_base_frame': 'base_link',
                           'odom_publish_frequency': '50'}.items():
            _child(odom, key).text = value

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
        ET.SubElement(robot, 'link', {'name': f'{model_name}/camera_link/camera'})
        camera_frame_joint = ET.SubElement(robot, 'joint', {
            'name': 'camera_gazebo_frame_joint', 'type': 'fixed'})
        _child(camera_frame_joint, 'parent', link='camera_link')
        _child(camera_frame_joint, 'child', link=f'{model_name}/camera_link/camera')
        _child(camera_frame_joint, 'origin', xyz='0 0 0',
               rpy='0 0 1.57079632679')
        for color in ('depth', 'color'):
            frame_name = f'camera_{color}_optical_frame'
            ET.SubElement(robot, 'link', {'name': frame_name})
            optical_joint = ET.SubElement(robot, 'joint', {
                'name': f'{frame_name}_joint', 'type': 'fixed'})
            _child(optical_joint, 'parent', link=f'{model_name}/camera_link/camera')
            _child(optical_joint, 'child', link=frame_name)
            _child(optical_joint, 'origin', xyz='0 0 0',
                   rpy='-1.57079632679 0 -1.57079632679')

        camera_gazebo = ET.SubElement(robot, 'gazebo', {'reference': 'camera_link'})
        camera = ET.SubElement(camera_gazebo, 'sensor', {
            'name': 'camera', 'type': 'rgbd'})
        _child(camera, 'gz_frame_id').text = f'{model_name}/camera_link/camera'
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


def drive_parameters(description):
    # CAD -Y maps to ROS +X and CAD +X to ROS +Y.
    robot = ET.fromstring(description)
    joints = {j.get('name'): j for j in robot.findall('joint')}
    child_to_joint = {j.find('child').get('link'): j for j in robot.findall('joint')}

    def xy_in_rover(joint):
        x, y, _ = map(float, joint.find('origin').get('xyz').split())
        parent = joint.find('parent').get('link')
        while parent != 'Rover' and parent in child_to_joint:
            pj = child_to_joint[parent]
            px, py, _ = map(float, pj.find('origin').get('xyz').split())
            x += px
            y += py
            parent = pj.find('parent').get('link')
        return x, y

    params = {'radius': WHEEL_RADIUS}
    for name in STEERING_JOINTS.values():
        x, y = xy_in_rover(joints[name])
        params[name.removesuffix('_steering_joint')] = [-y, x]
    return params
