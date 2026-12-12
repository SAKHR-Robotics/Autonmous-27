"""Ground split regressions. Real scene generation stays in master testing/."""
import numpy as np
import pytest

from terrain_geometry.ground_removal import GroundRemoval, _refine_patchwork_split


@pytest.mark.parametrize("level,slope", [(0., 0.), (-0.4282915, 0.), (-0.2, 0.08)])
def test_recover_connected_floor_and_keep_object_returns(level, slope):
    x, y = np.meshgrid(np.arange(0.4, 3., 0.05), np.arange(-1., 1., 0.05))
    floor = np.column_stack((x.ravel(), y.ravel(), (level + slope * x).ravel()))
    native = floor[:, 0] >= 0.9
    low_rock = np.array([[1.42, 0.32, level + slope * 1.42 + 0.05]])
    high_rock = np.array([[1.42, 0.32, level + slope * 1.42 + 0.3]])
    native_ground = np.vstack((floor[native], low_rock))
    native_obstacles = np.vstack((floor[~native], high_rock))

    ground, obstacles = _refine_patchwork_split(native_ground, native_obstacles, 0.2, 10., 0.015)
    assert len(ground) == len(floor)
    np.testing.assert_allclose(ground[:, 2], level + slope * ground[:, 0], atol=1e-6)
    np.testing.assert_allclose(obstacles, np.vstack((low_rock, high_rock)))


def test_preserve_disconnected_out_of_range_step_and_drop_returns():
    x, y = np.meshgrid(np.arange(0.4, 3., 0.05), np.arange(-1., 1., 0.05))
    floor = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, -0.2)))
    rejected = np.array([[5., 0., -0.2], [0.39, 0., -0.2],
                         [2., 0., -0.15], [2., 0., -0.31]])
    ground, obstacles = _refine_patchwork_split(floor, rejected, 0.4, 10., 0.015)
    np.testing.assert_array_equal(ground, floor)
    np.testing.assert_array_equal(obstacles, rejected)


def test_unsupported_or_disabled_correction_preserves_native_labels():
    x, y = np.meshgrid(np.arange(0.4, 3., 0.05), np.arange(-1., 1., 0.05))
    floor = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, -0.2)))
    rejected = np.array([[1., 0., -0.2]])
    steep = floor.copy()
    steep[:, 2] += 0.6 * (steep[:, 0] - 1.)
    for points, tolerance in ((floor, 0.), (floor[:12], 0.015), (steep, 0.015),
                              (floor[floor[:, 0] == 0.4], 0.015)):
        ground, obstacles = _refine_patchwork_split(points, rejected, 0.2, 10., tolerance)
        np.testing.assert_array_equal(ground, points)
        np.testing.assert_array_equal(obstacles, rejected)


@pytest.mark.parametrize("tolerance", [-0.1, np.nan, np.inf])
def test_invalid_plane_tolerance_rejected(tolerance):
    with pytest.raises(ValueError, match="ground_plane_tolerance_m"):
        GroundRemoval(ground_plane_tolerance_m=tolerance)


@pytest.mark.parametrize("floor_z,height", [(0., 0.2), (-0.2, 0.2), (-0.4282915, 0.4282915)])
@pytest.mark.parametrize("scenario", ["ground_only", "rocks_and_marker"])
def test_native_patchwork_on_existing_geometry_fixture(scenario, floor_z, height):
    # The optional feeder supplies data only. Never substitute the fallback
    # when checking the production native backend in the Jazzy image.
    scene = pytest.importorskip("perception_test_tools.scene")
    optical, *_ = scene.make_scene(scenario, ground_z_offset=floor_z)
    xyz = optical @ scene.OPTICAL_TO_BASE.T.astype(np.float32) + scene.MOUNT.astype(np.float32)
    expected_floor = np.isclose(xyz[:, 2], floor_z, atol=1e-5)
    segmenter = GroundRemoval(sensor_height=height, backend="patchwork")
    for _ in range(5):  # exercise initial and adapted Patchwork++ thresholds
        ground, obstacles = segmenter.segment(xyz)
        assert len(ground) == expected_floor.sum()
        assert len(ground) + len(obstacles) == len(xyz)
        np.testing.assert_allclose(ground[:, 2], floor_z, atol=1e-5)
        if scenario == "rocks_and_marker":
            expected_rock = xyz[~expected_floor]
            np.testing.assert_allclose(obstacles.min(axis=0), expected_rock.min(axis=0))
            np.testing.assert_allclose(obstacles.max(axis=0), expected_rock.max(axis=0))
