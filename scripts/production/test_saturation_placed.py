import math

import numpy as np
import pytest

from chain_execution import audit_states
from luggage_description.collision_policy import PENETRATION_TOLERANCE_M as TOL
from test_simulation_saturation import GEOMETRY, dynamic_steps


def audit(rows, events, geometry=GEOMETRY):
    return audit_states(iter(rows), events, geometry, 1, 10**7, 2, len(rows), np.eye(4), dynamic=True)


def position(row, xyz, *, support=False, yaw=0.):
    pose = [*xyz, 0., 0., math.sin(yaw/2), math.cos(yaw/2)]
    row['bodies'][1][:7] = pose
    if len(row['bodies']) == 2:
        row['pose'] = pose
    if support:
        row['floor_contacts'][1] = 0
        row['support_pairs'] = [[0, 1, 1]]


def placed(xyz, **kwargs):
    rows, events = dynamic_steps()
    for row in rows[events[-1]['seq']:]:
        position(row, xyz, **kwargs)
    return rows, events


def test_rotating_into_a_neighbor_and_back_during_settlement():
    rows, events = placed([-.09, 0., .1])
    assert len(audit(rows, events)) == 2
    position(rows[-100], [-.09, 0., .1], yaw=math.pi/4)
    with pytest.raises(ValueError, match='PLACED_PENETRATION'):
        audit(rows, events)


@pytest.mark.parametrize('index', [206, 305, -1])
def test_even_a_single_side_penetration_is_rejected(index):
    rows, events = placed([-.1 - TOL/2, 0., .1])
    assert len(audit(rows, events)) == 2
    position(rows[index], [-.1 - 2*TOL, 0., .1])
    with pytest.raises(ValueError, match='PLACED_PENETRATION'):
        audit(rows, events)


def test_exact_side_contact_limit_is_inclusive():
    points, deck = GEOMETRY
    shifted = points.copy()
    shifted[:, 0] = np.where(points[:, 0] > 0, .4, 0.)
    rows, events = placed([-TOL, 0., .1])
    assert len(audit(rows, events, (shifted, deck))) == 2
    position(rows[-1], [math.nextafter(-TOL, -math.inf), 0., .1])
    with pytest.raises(ValueError, match='PLACED_PENETRATION'):
        audit(rows, events, (shifted, deck))


def test_overlapping_bounds_do_not_imply_hull_penetration():
    rows, events = placed([-.12, .19, .1], yaw=math.pi/4)
    assert len(audit(rows, events)) == 2


def test_two_layers_can_contact_within_policy():
    rows, events = placed([-.4, 0., .3 - TOL/2], support=True)
    first, second = audit(rows, events)
    assert first['settlement']['minimum_floor_contacts'] == 1
    assert second['settlement']['minimum_floor_contacts'] == 0
    assert second['settlement']['minimum_support_contacts'] == 1
    position(rows[-1], [-.4, 0., .3 - 2*TOL], support=True)
    with pytest.raises(ValueError, match='PLACED_PENETRATION'):
        audit(rows, events)


def test_release_may_fall_before_settlement_but_cannot_report_floor_contact_in_air():
    rows, events = dynamic_steps()
    first = events[-1]['seq']
    position(rows[first], [.4, 0., .12])
    rows[first]['floor_contacts'][1] = rows[first]['support_contacts'][1] = 0
    assert len(audit(rows, events)) == 2
    rows[first]['floor_contacts'][1] = rows[first]['support_contacts'][1] = 1
    with pytest.raises(ValueError, match='PLACED_FLOOR'):
        audit(rows, events)


@pytest.mark.parametrize('xyz', [
    [-.4, 0., .3 + 2*TOL], [.1, 0., .3], [-.1, 0., .11],
])
def test_claimed_support_must_be_under_the_box(xyz):
    rows, events = placed(xyz, support=True)
    with pytest.raises(ValueError, match='PLACED_SUPPORT'):
        audit(rows, events)


def test_forged_floor_contact_during_later_arrival():
    rows, events = dynamic_steps()
    rows[300]['bodies'][0][2] += 2*TOL
    with pytest.raises(ValueError, match='PLACED_FLOOR'):
        audit(rows, events)


def test_later_rotation_moves_the_hull_even_when_center_is_stationary():
    rows, events = dynamic_steps()
    rows[300]['bodies'][0][3:7] = [0., 0., 0., -1.]
    assert len(audit(rows, events)) == 2
    rows[300]['bodies'][0][3:7] = [0., 0., 1., 0.]
    with pytest.raises(ValueError, match='PLACED_DRIFT'):
        audit(rows, events)


def test_zero_volume_cargo_cannot_disable_geometry():
    rows, events = dynamic_steps()
    with pytest.raises(ValueError, match='PLACED_GEOMETRY'):
        audit(rows, events, (GEOMETRY[0][:4], GEOMETRY[1]))
