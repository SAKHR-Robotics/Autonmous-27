"""The actual rover description must leave the EKF's body frame unparented."""
from pathlib import Path
import importlib.util
import xml.etree.ElementTree as ET

import pytest

def test_rover_root_and_gazebo_odometry_match_ekf():
    workspace = Path(__file__).resolve().parents[3]
    package = workspace / 'Rover/my_robot_description'
    source_urdf = package / 'urdf/MarsRover1.urdf'
    builder_path = package / 'launch/mars_rover1_description.py'
    spec = importlib.util.spec_from_file_location('mars_rover1_model_builder', builder_path)
    builder_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(builder_module)
    description = ET.fromstring(builder_module.build_description(
        str(source_urdf), str(package), model_name='MarsRover1', enable_sensors=True))
    assert description.get('name') == 'MarsRover1'
    links = {link.attrib['name'] for link in description.findall('link')}
    children = [joint.find('child').attrib['link'] for joint in description.findall('joint')]
    assert len(children) == len(set(children)), 'URDF children must have one parent'
    assert links - set(children) == {'base_link'}
    footprint = description.find("joint[@name='base_footprint_joint']")
    assert footprint.find('parent').attrib['link'] == 'base_link'
    assert footprint.find('child').attrib['link'] == 'base_footprint'
    assert [float(v) for v in footprint.find('origin').attrib['xyz'].split()] == pytest.approx([0., 0., -.4282915])
    plugin = description.find("gazebo/plugin[@name='gz::sim::systems::DiffDrive']")
    assert plugin.findtext('frame_id') == 'odom'
    assert plugin.findtext('child_frame_id') == 'base_link'
    imu = description.find("gazebo[@reference='imu_link']/sensor[@name='imu_sensor']")
    assert imu is not None
    assert imu.findtext('gz_frame_id') == 'imu_link'
    camera = description.find("gazebo[@reference='camera_link']/sensor[@name='camera']")
    assert camera is not None
    assert camera.findtext('gz_frame_id') == 'MarsRover1/camera_link/camera'
    assert "camera_depth_optical_frame" in links
    assert "camera_color_optical_frame" in links
    camera_frame_joint = description.find("joint[@name='camera_gazebo_frame_joint']")
    assert camera_frame_joint.find('parent').get('link') == 'camera_link'
    assert camera_frame_joint.find('child').get('link') == 'MarsRover1/camera_link/camera'
    assert [float(value) for value in camera_frame_joint.find('origin').get('rpy').split()] == pytest.approx([0., 0., 1.57079632679])
    assert float(plugin.findtext('wheel_separation')) == pytest.approx(0.71044)
    rover_collision = description.find("link[@name='Rover']/collision/geometry/box")
    assert rover_collision is not None
    assert rover_collision.get('size') == '0.6 0.48 0.15'
    left_joints = [element.text for element in plugin.findall('left_joint')]
    right_joints = [element.text for element in plugin.findall('right_joint')]
    assert set(left_joints) == {'left_front_wheel_joint', 'left_rear_wheel_joint'}
    assert set(right_joints) == {'right_front_wheel_joint', 'right_rear_wheel_joint'}
    assert {joint.get('name') for joint in description.findall('joint')} >= {
        'left_front_wheel_joint', 'left_rear_wheel_joint',
        'right_front_wheel_joint', 'right_rear_wheel_joint',
    }
    assert all(
        joint.find('axis').get('xyz') == '-1 0 0'
        for joint in description.findall('joint')
        if joint.get('name') in {
            'left_front_wheel_joint', 'left_rear_wheel_joint',
            'right_front_wheel_joint', 'right_rear_wheel_joint',
        }
    )

    source = ET.parse(source_urdf).getroot()
    rover_visual_mesh = description.find(
        "link[@name='Rover']/visual/geometry/mesh").get('filename')
    assert rover_visual_mesh.endswith('meshes/sim/Rover.STL')
    steering_source = source.find("joint[@name='Joint1']")
    assert steering_source.get('type') == 'revolute'
    assert [float(steering_source.find('limit').get(key)) for key in ('lower', 'upper')] == pytest.approx([-1.57, 1.57])
    assert description.find("joint[@name='Joint1']").get('type') == 'fixed'
    assert source.find("joint[@name='Joint2']/axis").get('xyz') == '1 0 0'


def test_gazebo_launch_quotes_selected_world_path():
    from launch import LaunchContext
    from launch.actions import ExecuteProcess
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

    workspace = Path(__file__).resolve().parents[3]
    path = workspace / 'Rover/my_robot_description/launch/gazebo.launch.py'
    spec = importlib.util.spec_from_file_location('rover_gazebo_contract', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    selected = '/tmp/selected Mars Yard_R&A.world'
    context.launch_configurations.update(world=selected, bridge_sim_tf='false',
                                         publish_map_tf='false', publish_camera_tf='false')
    actions = module.launch_setup(context)
    gazebo = next(action for action in actions if isinstance(action, ExecuteProcess))
    command = [perform_substitutions(context, normalize_to_list_of_substitutions(arg))
               for arg in gazebo.cmd]
    assert command[-4:] == ['-s', '-r', '--headless-rendering', selected]
