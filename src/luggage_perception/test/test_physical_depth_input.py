"""Sensor coordinates/range semantics independent of ROS and simulator output."""
import numpy as np
import pytest
from luggage_perception.physical_depth_input import PhysicalRangePolicy, prepare_physical_depth


@pytest.mark.parametrize('modality,expected', [('rgbd', [0, 1]), ('lidar', [0, 1, 2, 4])])
def test_sensor_range_domain_and_exact_limits(modality, expected):
    points = np.array([(0., 0., 1.), (0., 0., 2.), (0., 0., -1.),
        (0., 0., 0.), (0., 0., 3.), (0., 0., float('nan'))])
    result, labels, counts = prepare_physical_depth(points, (0., 0., 0.),
        np.eye(3), modality, PhysicalRangePolicy(1., 2.))
    np.testing.assert_array_equal(result, points[expected])
    assert labels is None and counts['accepted'] == len(expected)
    assert counts['nonfinite'] == 1 and counts['raw'] == 6
    assert not result.flags.writeable


def test_optical_z_filter_does_not_crop_lidar_and_labels_stay_aligned():
    points = np.array([(2., 0., 1.), (0., 0., -1.), (0., 0., 3.)])
    optical, _, _ = prepare_physical_depth(points, (0., 0., 0.), np.eye(3),
        'rgbd', PhysicalRangePolicy(.5, 2.))
    np.testing.assert_array_equal(optical, points[:1])
    lidar, labels, _ = prepare_physical_depth(points, (0., 0., 0.), np.eye(3),
        'lidar', PhysicalRangePolicy(.5, 2.), (0, 1, 0))
    np.testing.assert_array_equal(lidar, points)
    assert labels == (0, 1, 0)


def test_proper_transform_keeps_sensor_zero_as_origin_and_no_quantization():
    rotation = np.array([(0., 0., 1.), (0., 1., 0.), (-1., 0., 0.)])
    point = np.array([(0.001234567, .002345678, 1.012345678)])
    origin = np.array((2.123456789, 3., 4.))
    out, _, _ = prepare_physical_depth(point, origin, rotation, 'rgbd',
                                      PhysicalRangePolicy(.5, 2.))
    np.testing.assert_array_equal(out, point @ rotation.T + origin)


@pytest.mark.parametrize('minimum,maximum', [(0., 1.), (2., 1.), (1., float('nan'))])
def test_invalid_range_rejected(minimum, maximum):
    with pytest.raises(ValueError):
        PhysicalRangePolicy(minimum, maximum)


@pytest.mark.parametrize('rotation,origin', [(-np.eye(3), (0., 0., 0.)),
    (np.eye(3)*2, (0., 0., 0.)), (np.eye(3), (float('nan'), 0., 0.))])
def test_invalid_rigid_transform_rejected(rotation, origin):
    with pytest.raises(ValueError):
        prepare_physical_depth([(0., 0., 1.)], origin, rotation, 'rgbd', PhysicalRangePolicy(.5, 2.))


@pytest.mark.parametrize('modality,labels', [('rgbd', (1,)), ('lidar', (2,)), ('lidar', ())])
def test_structure_label_boundary(modality, labels):
    with pytest.raises(ValueError):
        prepare_physical_depth([(0., 0., 1.)], (0., 0., 0.), np.eye(3),
            modality, PhysicalRangePolicy(.5, 2.), labels)
