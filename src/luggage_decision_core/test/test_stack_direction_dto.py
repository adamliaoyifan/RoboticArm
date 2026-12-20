"""Measured end-direction evidence on the decision input (stack-margin-01 P1.2)."""
import math

import numpy as np
import pytest

from luggage_decision_tools.input_geometry import (
    bearing_direction_body_frame,
    stamp_measured_directions,
    validated_direction,
)


def evidence(yaw=0.5, kind='body_slope', uncertainty=0.02, confidence=0.9):
    return dict(yaw_rad=yaw, kind=kind, uncertainty_rad=uncertainty,
                confidence=confidence)


def test_validated_direction_accepts_measured_kinds_and_ranges():
    for kind in ('body_slope', 'wheel_ends'):
        assert validated_direction(evidence(kind=kind))['kind'] == kind
    assert validated_direction(evidence(yaw=math.pi))['yaw_rad'] == math.pi


@pytest.mark.parametrize('mutation,reason', [
    (dict(kind='top_axis'), 'UNSUPPORTED_MEASURED_DIRECTION_KIND'),
    (dict(yaw_rad=math.pi + 0.1), 'DIRECTION_YAW_OUT_OF_RANGE'),
    (dict(yaw_rad=-math.pi), 'DIRECTION_YAW_OUT_OF_RANGE'),
    (dict(uncertainty_rad=math.pi / 2), 'DIRECTION_UNCERTAINTY_OUT_OF_RANGE'),
    (dict(uncertainty_rad=-0.01), 'DIRECTION_UNCERTAINTY_OUT_OF_RANGE'),
    (dict(confidence=1.5), 'DIRECTION_CONFIDENCE_OUT_OF_RANGE'),
    (dict(confidence=-0.1), 'DIRECTION_CONFIDENCE_OUT_OF_RANGE'),
])
def test_validated_direction_refuses_out_of_contract_values(mutation, reason):
    value = evidence()
    value.update(mutation)
    with pytest.raises(ValueError, match=reason):
        validated_direction(value)


def patch(lower, upper, z):
    return dict(lower=[lower[0], lower[1], z], upper=[upper[0], upper[1], z],
                z_container=z, observed=True, authority='measured')


def placed_box(box_id, lower, upper):
    return dict(id=box_id, lower=list(lower), upper=list(upper))


def test_stamp_attributes_contained_top_only():
    supports = [patch((-0.65, -0.75), (-0.4, -0.35), 0.78),
                patch((-0.4, -0.75), (0.1, -0.35), 0.78),
                patch((-0.745, -0.985), (0.745, 0.985), 0.53)]
    placed = [placed_box('lower-a', (-0.65, -0.75, 0.53), (-0.15, -0.35, 0.78))]
    stamp_measured_directions(supports, placed,
                              {'lower-a': evidence()})
    assert supports[0]['measured_direction']['yaw_rad'] == 0.5
    # The second rectangle extends past the box's own footprint, so it does
    # not name this box's direction alone.
    assert 'measured_direction' not in supports[1]
    # The floor rectangle never receives a box direction.
    assert 'measured_direction' not in supports[2]


def test_stamp_stays_unmeasured_when_two_boxes_share_the_rectangle():
    supports = [patch((-0.65, -0.75), (0.1, -0.35), 0.78)]
    placed = [placed_box('lower-a', (-0.65, -0.75, 0.53), (-0.4, -0.35, 0.78)),
              placed_box('lower-b', (-0.4, -0.75, 0.53), (0.1, -0.35, 0.78))]
    stamp_measured_directions(supports, placed,
                              {'lower-a': evidence(), 'lower-b': evidence()})
    assert 'measured_direction' not in supports[0]


def test_stamp_stays_unmeasured_for_height_mismatch_and_unknown_id():
    supports = [patch((-0.65, -0.75), (-0.4, -0.35), 0.70)]
    placed = [placed_box('lower-a', (-0.65, -0.75, 0.53), (-0.15, -0.35, 0.78))]
    stamp_measured_directions(supports, placed, {'lower-a': evidence()})
    assert 'measured_direction' not in supports[0]
    stamp_measured_directions(supports, placed, {'other': evidence()})
    assert 'measured_direction' not in supports[0]


def test_stamp_validates_evidence_shape():
    supports = [patch((-0.65, -0.75), (-0.4, -0.35), 0.78)]
    placed = [placed_box('lower-a', (-0.65, -0.75, 0.53), (-0.15, -0.35, 0.78))]
    with pytest.raises(ValueError, match='UNSUPPORTED_MEASURED_DIRECTION_KIND'):
        stamp_measured_directions(supports, placed,
                                  {'lower-a': evidence(kind='top_axis')})


def test_body_frame_conversion_uses_the_pick_yaw():
    yaw_pick = math.radians(30.)
    rotation = np.array([[math.cos(yaw_pick), -math.sin(yaw_pick), 0.],
                         [math.sin(yaw_pick), math.cos(yaw_pick), 0.],
                         [0., 0., 1.]])
    pick = np.eye(4)
    pick[:3, :3] = rotation
    converted = bearing_direction_body_frame(evidence(yaw=math.radians(40.)), pick)
    assert converted['yaw_rad'] == pytest.approx(math.radians(10.))
    assert converted['kind'] == 'body_slope'
    assert converted['uncertainty_rad'] == 0.02


def test_body_frame_conversion_wraps_into_the_open_range():
    pick = np.eye(4)
    converted = bearing_direction_body_frame(evidence(yaw=math.pi), pick)
    assert -math.pi < converted['yaw_rad'] <= math.pi
    matrix = np.eye(4)
    matrix[:3, :3] = np.array([[-1., 0., 0.], [0., -1., 0.], [0., 0., 1.]])
    converted = bearing_direction_body_frame(
        evidence(yaw=math.radians(179.)), matrix)
    assert converted['yaw_rad'] == pytest.approx(math.radians(179. - 180.))


@pytest.mark.parametrize("slope,expected", [(-.007, 0.), (.007, math.pi), (.0, None), (.03, None)])
def test_slope_from_fresh_endpoints_only(slope, expected):
    from types import SimpleNamespace
    from luggage_decision_tools.input_geometry import placed_directions
    geom = SimpleNamespace(object_id='lower', nominal_dimensions_wdh=(.5, .4, .25))
    placed = SimpleNamespace(geometry=geom, nominal_translation=(.25, .2, .655),
                             nominal_quaternion_xyzw=(0., 0., 0., 1.))
    grid = np.indices((25, 20))[0]
    surface = dict(resolution_m=.02, origin_xy_container=(0., 0.),
                   state=np.full(grid.shape, 'occupied'), confidence=np.full(grid.shape, 'sensor'))
    metadata = dict(measured_top_z_container=.78 + slope * (grid-12)*.02)
    assert not placed_directions([placed], surface, {}, .6)
    directions = placed_directions([placed], surface, metadata, .6)
    if expected is None:
        assert not directions
    else:
        assert directions['lower']['yaw_rad'] == pytest.approx(expected)
    surface['confidence'][:13] = 'model'
    assert not placed_directions([placed], surface, metadata, .6)


def test_merged_strip_preserves_area_without_adding_edge_support():
    supports = [patch((0., 0.), (.3, .4), .78)]
    placed = [placed_box('a', (.01, .015, .53), (.295, .385, .78))]
    stamp_measured_directions(supports, placed, {'a': evidence()}, .02)
    assert len(supports) == 5
    assert supports[0]['lower'] == [.01, .015, .78]
    assert supports[0]['upper'] == [.295, .385, .78]
    assert all(p['non_bearing'] and 'measured_direction' not in p for p in supports[1:])
    assert sum(np.prod(np.subtract(p['upper'], p['lower'])[:2])
               for p in supports) == pytest.approx(.12)


def test_settled_top_keeps_low_end_samples_without_relaxing_axis_gate():
    from types import SimpleNamespace
    from luggage_decision_tools.input_geometry import placed_directions
    geom = SimpleNamespace(object_id='lower', nominal_dimensions_wdh=(.5, .4, .25))
    lower = SimpleNamespace(geometry=geom, nominal_translation=(.25, .2, .915),
                            nominal_quaternion_xyzw=(0., 0., 0., 1.))
    x, y = np.indices((25, 20))
    surface = dict(resolution_m=.02, origin_xy_container=(0., 0.),
                   state=np.full(x.shape, 'occupied'), confidence=np.full(x.shape, 'sensor'))
    x, y = (x-12)*.02, (y-9.5)*.02
    # A 10 mm step formerly pulled the 42.3 degree main plane inside
    # the axis gate. Neither the trimmed nor the clipped fit may use it.
    z = 1.024 + .0055*x + .005*y - .010*((x < -.18) & (y > 0))
    clipped = np.where(z >= 1.020, z, np.nan)
    assert not placed_directions([lower], surface, dict(measured_top_z_container=clipped), .6)
    assert not placed_directions([lower], surface, dict(measured_top_z_container=z), .6)
    # A real settled slope spans the one-cell cut. Clipping the low end
    # loses the necessary physical coverage. The full settling band keeps it.
    low_top_z_container = 1.020 + .007*x
    clipped = np.where(low_top_z_container >= 1.020, low_top_z_container, np.nan)
    assert not placed_directions([lower], surface, dict(measured_top_z_container=clipped), .6)
    measured = placed_directions([lower], surface,
                                 dict(measured_top_z_container=low_top_z_container), .6)
    assert measured['lower']['yaw_rad'] == pytest.approx(math.pi)
    cross = 1.024 + .008*y
    assert not placed_directions([lower], surface, dict(measured_top_z_container=cross), .6)
