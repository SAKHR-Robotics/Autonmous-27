"""Check the generated simulation geometry while retaining the CAD export."""
from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
BUILDER = runpy.run_path(str(PACKAGE / 'launch/mars_rover1_description.py'))
SOURCE = PACKAGE / 'urdf/MarsRover1.urdf'


def test_optical_override_is_scoped_to_registered_pixels_and_calibration():
    options = BUILDER['optical_bridge_options']('test_scene')
    optical = options['parameters'][0]['override_frame_id']
    assert optical == 'camera_color_optical_frame'
    assert {target for _, target in options['remappings']} == {
        '/camera/image_raw', '/camera/depth/image_raw', '/camera/camera_info'}
    assert {arg.split('@')[0] for arg in options['arguments']} == {
        source for source, _ in options['remappings']}
    assert all('/world/test_scene/' in arg for arg in options['arguments'])
    assert all('PointCloud' not in arg for arg in options['arguments'])

    robot = ET.fromstring(BUILDER['build_description'](str(SOURCE), str(PACKAGE)))
    sensor = robot.find("gazebo[@reference='camera_link']/sensor[@name='camera']")
    native = sensor.findtext('gz_frame_id')
    assert native == 'MarsRover1/camera_link/camera'
    joint = robot.find(f"joint[@name='{optical}_joint']")
    assert joint.find('parent').get('link') == native
    assert joint.find('child').get('link') == optical
    assert [float(v) for v in joint.find('origin').get('rpy').split()] == pytest.approx(
        [-1.57079632679, 0., -1.57079632679])


@pytest.mark.parametrize('mode', ['locked', 'independent', 'coordinated', 'per_wheel'])
@pytest.mark.parametrize('rocker', [False, True])
def test_level_wheel_contacts_and_source_preserved(mode, rocker):
    before = SOURCE.read_bytes()
    robot = ET.fromstring(BUILDER['build_description'](
        str(SOURCE), str(PACKAGE), enable_sensors=False, steering_mode=mode, enable_rocker=rocker))
    heights = []
    for index, (steer_cad, _) in enumerate(BUILDER['WHEEL_JOINT_PAIRS'], 1):
        tire = f'Tire{index}'
        drive = next(j for j in robot.findall('joint')
                     if j.find('child').get('link') == tire)
        steer_name = (steer_cad if mode == 'locked'
                      else BUILDER['STEERING_JOINTS'][steer_cad])
        steer = robot.find(f"joint[@name='{steer_name}']")
        parent_link = steer.find('parent').get('link')
        assert (parent_link != 'Rover') == rocker
        parent_z = 0.0
        if parent_link != 'Rover':
            parent_joint = next(
                j for j in robot.findall('joint')
                if j.find('child').get('link') == parent_link)
            parent_z = float(parent_joint.find('origin').get('xyz').split()[2])
        radius = float(robot.find(
            f"link[@name='{tire}']/collision/geometry/cylinder").get('radius'))
        # All CAD assembly rotations are around Z; no vertical component
        # comes from their wheel collision's lateral center offset at neutral.
        heights.append(parent_z + float(steer.find('origin').get('xyz').split()[2]) +
                       float(drive.find('origin').get('xyz').split()[2]) - radius)
    assert max(heights) - min(heights) < 1e-9
    footprint_z = float(robot.find(
        "joint[@name='base_footprint_joint']/origin").get('xyz').split()[2])
    assert heights == pytest.approx([footprint_z] * 4, abs=1e-9)
    assert SOURCE.read_bytes() == before


def test_independent_steering_has_feedback_joints_and_no_diff_drive():
    robot = ET.fromstring(BUILDER['build_description'](
        str(SOURCE), str(PACKAGE), steering_mode='independent'))
    assert robot.find("gazebo/plugin[@name='gz::sim::systems::DiffDrive']") is None
    controllers = robot.findall(
        "gazebo/plugin[@name='gz::sim::systems::JointPositionController']")
    assert {p.findtext('joint_name') for p in controllers} == set(
        BUILDER['STEERING_JOINTS'].values())
    for name in BUILDER['STEERING_JOINTS'].values():
        joint = robot.find(f"joint[@name='{name}']")
        assert joint.get('type') == 'revolute'
        assert joint.find('axis').get('xyz') == '0 0 1'
        assert float(joint.find('limit').get('lower')) == pytest.approx(-1.57)
        assert float(joint.find('limit').get('upper')) == pytest.approx(1.57)


def test_per_wheel_mode_exposes_independent_steering_and_drive_controllers():
    robot = ET.fromstring(BUILDER['build_description'](
        str(SOURCE), str(PACKAGE), steering_mode='per_wheel'))
    assert robot.find("gazebo/plugin[@name='gz::sim::systems::DiffDrive']") is None
    steer_plugins = robot.findall(
        "gazebo/plugin[@name='gz::sim::systems::JointPositionController']")
    drive_plugins = robot.findall(
        "gazebo/plugin[@name='gz::sim::systems::JointController']")
    expected_steer = set(BUILDER['STEERING_JOINTS'].values())
    expected_drive = {name.replace('_steering_', '_wheel_') for name in expected_steer}
    assert {p.findtext('joint_name') for p in steer_plugins} == expected_steer
    assert {p.findtext('joint_name') for p in drive_plugins} == expected_drive
    assert {p.findtext('topic') for p in drive_plugins} == {
        f'/mars_rover1/{name}/command' for name in expected_drive}
    assert robot.find(
        "gazebo/plugin[@name='gz::sim::systems::OdometryPublisher']") is not None


def test_independent_rocker_joints_reparent_steering_and_preserve_drive_params():
    robot = ET.fromstring(BUILDER['build_description'](
        str(SOURCE), str(PACKAGE), steering_mode='coordinated', enable_rocker=True))
    left_j = robot.find("joint[@name='left_rocker_joint']")
    right_j = robot.find("joint[@name='right_rocker_joint']")
    assert left_j is not None and left_j.get('type') == 'revolute'
    assert right_j is not None and right_j.get('type') == 'revolute'
    assert left_j.find('axis').get('xyz') == '1 0 0'
    assert right_j.find('axis').get('xyz') == '1 0 0'
    assert robot.find("joint[@name='left_front_steering_joint']/parent").get('link') == 'LeftRocker'
    assert robot.find("joint[@name='left_rear_steering_joint']/parent").get('link') == 'LeftRocker'
    assert robot.find("joint[@name='right_front_steering_joint']/parent").get('link') == 'RightRocker'
    assert robot.find("joint[@name='right_rear_steering_joint']/parent").get('link') == 'RightRocker'
    params_on = BUILDER['drive_parameters'](BUILDER['build_description'](
        str(SOURCE), str(PACKAGE), steering_mode='coordinated', enable_rocker=True))
    params_off = BUILDER['drive_parameters'](BUILDER['build_description'](
        str(SOURCE), str(PACKAGE), steering_mode='coordinated', enable_rocker=False))
    for corner in ('left_front', 'left_rear', 'right_front', 'right_rear'):
        assert params_on[corner] == pytest.approx(params_off[corner], abs=1e-6)
