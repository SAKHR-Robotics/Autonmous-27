from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2, PointField
from rclpy.parameter import Parameter
from terrain_geometry.costmap_inflation import CostmapInflator
from terrain_geometry.ground_removal import GroundRemoval
from terrain_geometry.occupancy_grid import OccupancyGridGenerator
from terrain_geometry.outlier_filter import xyz_array_to_pointcloud2
from terrain_geometry.obstacle_features import ObstacleFeatureExtractor
from terrain_geometry.terrain_node import (
    TerrainGeometryNode, _feature_to_detection3d, _feature_to_grid_obstacle,
)
from terrain_geometry.visualization import ObstacleMarkerBuilder
from terrain_geometry.tf_transform import CloudFrameTransformer


def grid():
    return OccupancyGridGenerator(0.1, 10, 10, 0., 0., 0., 0., use_unknown_space=True,
        known_region_min_x=0., known_region_max_x=1., known_region_min_y=0., known_region_max_y=1.)


@pytest.mark.parametrize('rotated', [False, True])
def test_detection_marker_and_grid_share_asymmetric_box(rotated):
    points = np.array([[0.15, 0.25, 0.2], [0.16, 0.26, 0.2], [0.75, 0.45, 0.2]])
    feature, = ObstacleFeatureExtractor().extract_all({4: points})
    if rotated:  # Rotate a thin, long box by 90 degrees about Z.
        feature.obb_center = np.array([0.55, 0.45, 0.2])
        feature.obb_extents = np.array([0.6, 0.2, 0.0])
        feature.obb_quaternion = (0., 0., np.sqrt(0.5), np.sqrt(0.5))

    header = Header()
    bbox = _feature_to_detection3d(feature, header).bbox
    _, cube, label = ObstacleMarkerBuilder().build_marker_array([feature], header).markers
    assert cube.pose == bbox.center
    assert cube.scale == bbox.size
    assert bbox.size.z == pytest.approx(0.01)
    center = (0.55, 0.45) if rotated else (0.45, 0.35)
    for pose in (cube.pose, label.pose):
        assert (pose.position.x, pose.position.y) == pytest.approx(center)
    np.testing.assert_allclose(feature.centroid, points.mean(axis=0))

    msg, _ = grid().generate([_feature_to_grid_obstacle(feature)], header)
    expected = np.full((10, 10), -1)
    if rotated:
        expected[1:8, 4:7] = 100
    else:
        expected[2:5, 1:8] = 100
    np.testing.assert_array_equal(np.asarray(msg.data).reshape(10, 10), expected)


def test_unobserved_rectangle_is_not_free():
    msg, _ = grid().generate([], Header())
    assert set(msg.data) == {-1}


def test_only_finite_observed_ground_cells_are_free():
    msg, _ = grid().generate([], Header(), np.array([[0.25, 0.35, 0.], [np.nan, 0., 0.], [2., 2., 0.]]))
    assert list(msg.data).count(0) == 1
    assert msg.data[3 * 10 + 2] == 0


@pytest.mark.parametrize('inflate_unknown', [True, False])
def test_inflation_never_creates_free_observations(inflate_unknown):
    msg, _ = grid().generate([], Header())
    msg.data[0] = 100
    msg.data[99] = 0
    inflator = CostmapInflator(0.12, 0.35, 100.0, inflate_unknown_cells=inflate_unknown)
    result, _ = inflator.inflate(msg)
    assert result.data[0] == 100
    assert result.data[1] == (100 if inflate_unknown else -1)
    assert result.data[3] == (1 if inflate_unknown else -1)  # sub-unit decay
    assert result.data[4] == -1  # beyond the inflation radius
    assert result.data[99] == 0
    assert list(result.data).count(0) == 1


def test_legacy_free_space_requires_explicit_choice():
    generator = grid()
    generator.use_unknown_space = False
    assert set(generator.generate([], Header())[0].data) == {0}


@pytest.fixture
def node():
    rclpy.init()
    value = TerrainGeometryNode()
    yield value
    value.destroy_node()
    rclpy.shutdown()


def test_invalid_cloud_does_not_publish_valid_empty(node):
    node._local_bbox_pub = Mock()
    cloud = PointCloud2()
    cloud.header.stamp = node.get_clock().now().to_msg()
    node._cloud_callback(cloud)
    node._local_bbox_pub.publish.assert_not_called()
    assert node._health_ok is False


def test_valid_ground_only_clears_debug_clouds_and_ages_tracks(node, monkeypatch):
    header = Header(frame_id='base_link', stamp=node.get_clock().now().to_msg())
    floor = np.array([[1., 0., -0.2], [1., 1., -0.2], [2., 0., -0.2]], dtype=np.float32)
    monkeypatch.setattr(node._tf, "transform_points", lambda points, *args: points)
    monkeypatch.setattr(node._ground_removal, "segment", lambda points: (points, points[:0]))
    node._publish_debug_topics = True
    node._tracker = Mock()
    node._tracker.update.return_value = []
    node._local_bbox_pub = Mock()
    node._voxel_cloud_pub = Mock()
    node._clustered_cloud_pub = Mock()
    node._process_cloud(xyz_array_to_pointcloud2(floor, header))
    assert node._health_ok
    node._tracker.update.assert_called_once_with([])
    assert node._local_bbox_pub.publish.call_args.args[0].detections == []
    for pub in (node._voxel_cloud_pub, node._clustered_cloud_pub):
        cloud = pub.publish.call_args.args[0]
        assert cloud.width == 0
        assert cloud.header == header


def test_native_rock_then_clear_floor_through_terrain_callback(node, monkeypatch):
    scene = pytest.importorskip("perception_test_tools.scene")
    matrix = np.eye(4)
    matrix[:3, :3] = scene.OPTICAL_TO_BASE
    matrix[:3, 3] = scene.MOUNT
    monkeypatch.setattr(node._tf, "_get_transform_matrix", lambda *args: matrix)
    height = 0.4282915
    node._ground_removal = GroundRemoval(sensor_height=height, backend="patchwork")
    node._local_bbox_pub = Mock()
    for index, scenario in enumerate(("rocks_and_marker", "ground_only"), start=1):
        optical, *_ = scene.make_scene(scenario, ground_z_offset=-height)
        header = Header(frame_id="test_camera_optical_frame", stamp=node.get_clock().now().to_msg())
        node._cloud_callback(xyz_array_to_pointcloud2(optical, header))
        assert node._health_ok, node._health_reason
        assert node._local_bbox_pub.publish.call_count == index
        result = node._local_bbox_pub.publish.call_args.args[0]
        assert result.header.frame_id == "base_link"
        assert result.header.stamp == header.stamp
        if scenario == "ground_only":
            assert not result.detections
        else:
            rock, = result.detections
            pos, size = rock.bbox.center.position, rock.bbox.size
            # One voxel of allowance for downsampling and edge filtering.
            assert (pos.x, pos.y, pos.z) == pytest.approx((2., 0.6, 0.25 - height), abs=0.05)
            assert (size.x, size.y, size.z) == pytest.approx((0.4, 0.4, 0.4), abs=0.05)


def test_failure_grid_uses_target_frame_and_unknown(node):
    grids = []
    node._costmap_pub = type('Capture', (), {'publish': lambda self, msg: grids.append(msg)})()
    node._enable_costmap = True
    cloud = PointCloud2()
    cloud.header.frame_id = 'camera_optical'
    cloud.header.stamp = node.get_clock().now().to_msg()
    node._unavailable(cloud, 'invalid test input')
    assert grids[0].header.frame_id == 'base_link'
    assert set(grids[0].data) == {-1}


def test_healthy_diagnostics_do_not_replace_map_with_unknown(node):
    unknown = []
    node._publish_unknown = unknown.append
    node._enable_costmap = True
    node._last_input_time = node._last_processing_time = node.get_clock().now().nanoseconds*1e-9
    node._health_ok = True
    node._publish_health()
    assert unknown == []


def test_invalid_field_datatype_reports_unavailable_instead_of_crashing(node):
    cloud = PointCloud2(width=1, height=1, point_step=12, row_step=12, data=bytes(12),
        fields=[PointField(name='x', offset=0, datatype=99, count=1)])
    cloud.header.stamp = node.get_clock().now().to_msg()
    node._cloud_callback(cloud)
    assert not node._health_ok
    assert 'processing failed' in node._health_reason


def test_terrain_relinquishes_obstacle_publisher_when_memory_owns_output(node):
    node.set_parameters([Parameter('publish_to_obstacles_only', value=False)])
    assert not node.get_publishers_info_by_topic('/perception/obstacles_only')
    node.set_parameters([Parameter('publish_to_obstacles_only', value=True)])
    assert len(node.get_publishers_info_by_topic('/perception/obstacles_only')) == 1
