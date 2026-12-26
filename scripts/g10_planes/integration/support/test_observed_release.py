"""S0 sensor, actual O owner, D2 freshness gate and overlapping next pose."""
from dataclasses import replace
import json
import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_description.placement_rotation import PlacementRotation
from luggage_planning.placement_prior.contracts import Transform
from g10_planes.integration.support.observed_release import _withdraw_declaration, observe_release
from g10_planes.integration.support.selection import empty_map


WDH = (.550, .400, .250)


@pytest.fixture(scope='module')
def initial():
    return empty_map()


def _pair(*, side=False, yaw=0., floor=0., wdh=WDH):
    rotation = PlacementRotation(yaw, side)
    z = floor + rotation.extents(wdh)[2] / 2
    planned = Transform((.1, -.08, z), rotation.quaternion())
    return replace(planned, translation=(.1, -.08, z + .05)), planned


def test_withdrawal_preserves_sensor_unknown_and_inactive_cells():
    # Two X columns at three Z levels, including a sensor-free cell.
    columns = [dict(x=0, y=0, known_count=2), dict(x=1, y=0, known_count=2)]
    states, sources = _withdraw_declaration(
        bytes([1, 1, 0, 2, 1, 3]), bytes([2, 1, 0, 1, 2, 0]), columns, (2, 1, 3))
    assert states == bytes([0, 1, 0, 2, 0, 3])
    assert sources == bytes([0, 1, 0, 1, 0, 0])
    assert [(c['known_count'], c['sensor_known_count']) for c in columns] == [(0, 0), (2, 2)]


@pytest.mark.parametrize('side,yaw', [
    (False, 0.), (False, math.pi/2), (True, math.pi), (True, 3*math.pi/2)])
def test_fresh_top_and_next_pose(tmp_path, initial, side, yaw):
    released, planned = _pair(side=side, yaw=yaw)
    result = observe_release(released, planned, WDH, initial=initial, path=tmp_path)
    assert result['accepted'], result['reason']
    assert result['truth']['top_face'] == ('+D' if side else '+H')
    assert result['truth']['settled_container']['translation'] == planned.translation
    assert result['receipt']['status'] == 'INTEGRATED'
    assert result['receipt']['raw_points'] == result['raw']['optical_returns'] > 0
    assert result['before']['observed_revision'] == 0 and result['after']['observed_revision'] == 1
    assert result['after']['last_integrated_stamp_ns'] == result['settled_ns'] > result['release_ns']
    assert result['before']['content_sha256'] != result['after']['content_sha256']
    assert result['after']['map_revision'] > result['before']['map_revision']
    assert result['native']['content_sha256'] != result['after']['content_sha256']
    assert dict(result['native'], content_sha256=result['after']['content_sha256']) == result['after']
    coverage = result['coverage']
    assert coverage['matched_columns'] == coverage['expected_columns'] > 0
    assert coverage['min_observed_ratio'] == coverage['observed_ratio'] == 1.
    assert coverage['top_tilt_rad'] < .1
    assert coverage['expected_top_z_container'] == pytest.approx(WDH[1 if side else 2])
    assert result['records']['observed_release.json']['accepted']
    assert result['records']['observed_release.json']['source'] == result['after']
    assert result['empty_query']['accepted'] and result['overlap_rejected']
    assert result['next_query']['content_sha256'] == result['after']['content_sha256']
    assert result['next_query']['reason'] == 'edge_occupied_overlap'
    assert result['next_query']['penetration_columns'] > 0
    states = np.fromfile(tmp_path / 'states.bin', dtype='u1')
    sources = np.fromfile(tmp_path / 'sources.bin', dtype='u1')
    native_states = np.fromfile(tmp_path / 'native_states.bin', dtype='u1')
    native_sources = np.fromfile(tmp_path / 'native_sources.bin', dtype='u1')
    declared = native_sources == 2
    assert result['withdrawn_declared_cells'] == declared.sum() > 0
    assert (native_states[declared] == 1).all()
    assert np.array_equal(states, np.where(declared, 0, native_states))
    assert np.array_equal(sources, np.where(declared, 0, native_sources))
    # A buried centre in this settled box is hidden from the ceiling camera.
    # The opacity of the body cannot grant free space beneath the top.
    nx, ny, _ = initial.volume.dimensions_xyz
    x, y, z = np.floor((np.array(planned.translation) - initial.volume.origin_container)
                       / initial.volume.resolution_m).astype(int)
    centre = x + nx * (y + ny * z)
    assert declared[centre] and states[centre] == sources[centre] == 0
    assert not (sources == 2).any()
    assert np.count_nonzero(states == 2) == result['receipt']['hit_keys']
    assert (sources[states == 2] == 1).all()
    assert initial.volume.states.count(b'\x02') == 0


@pytest.mark.parametrize('fault', ['missing', 'old', 'before_settle'])
def test_adoption_requires_fresh_frame(tmp_path, initial, fault):
    result = observe_release(*_pair(), WDH, initial=initial, fault=fault, path=tmp_path)
    assert not result['accepted'] and not result['overlap_rejected']
    assert result['reason'] == 'POST_RELEASE_OBSERVATION_NOT_EVALUATED'
    assert result['coverage'] is None and result['next_query'] is None
    if fault == 'missing':
        assert result['before'] == result['after'] and result['raw'] is None
        assert not (tmp_path / 'frame.json').exists()
    else:
        assert result['receipt']['status'] == 'INTEGRATED'
        assert result['after']['last_integrated_stamp_ns'] < result['settled_ns']
        assert result['after']['last_integrated_stamp_ns'] == (
            result['release_ns'] if fault == 'old' else result['settled_ns'] - 1)


@pytest.mark.parametrize('fault', ['offset', 'occluded', 'wrong_top'])
def test_new_map_alone_cannot_admit_wrong_or_hidden_top(tmp_path, initial, fault):
    result = observe_release(*_pair(side=True), WDH, initial=initial, fault=fault, path=tmp_path)
    assert not result['accepted'] and result['next_query'] is None
    assert result['reason'] == 'POST_RELEASE_TARGET_NOT_OBSERVED'
    assert result['after']['map_revision'] > result['before']['map_revision']
    assert result['receipt']['hit_keys'] > 0
    assert result['coverage']['observed_ratio'] < 1.
    assert not result['records']['observed_release.json']['accepted']


def test_changing_only_the_plan_cannot_move_the_sensor_hits(tmp_path, initial):
    released, planned = _pair()
    other = replace(planned, translation=(-.12, -.08, .125))
    first = observe_release(released, planned, WDH, initial=initial, path=tmp_path / 'first')
    second = observe_release(released, other, WDH, initial=initial, path=tmp_path / 'other')
    assert first['accepted'] and second['reason'] == 'POST_RELEASE_TARGET_NOT_OBSERVED'
    assert first['raw'] == second['raw'] and first['after'] == second['after']
    for filename in ('depth_m.npy', 'frame.json', 'states.bin', 'sources.bin'):
        assert (tmp_path / 'first' / filename).read_bytes() == (tmp_path / 'other' / filename).read_bytes()
    cloud = json.loads((tmp_path / 'first/frame.json').read_text())['observation']
    assert min(p[2] for p in cloud['points_m']) == pytest.approx(1. - WDH[2])


def test_nonzero_floor_and_measured_pose(tmp_path):
    wdh = (.552, .453, .263)  # R08
    released, planned = _pair(floor=.53, wdh=wdh)
    released = replace(released, translation=(.101, -.079, released.translation[2]),
                       quaternion_xyzw=Rotation.from_euler('x', .001).as_quat())
    result = observe_release(released, planned, wdh, floor=.53, path=tmp_path)
    assert result['accepted'], result['reason']
    assert result['truth']['settled_container']['translation'] == pytest.approx((.101, -.079, .6615))
    assert result['coverage']['expected_top_z_container'] == pytest.approx(.793)
    assert result['next_query']['bottom_z_floor_relative_container_m'] == pytest.approx(0.)


def test_actual_wrong_face_and_tilt_cannot_be_levelled_into_success(tmp_path, initial):
    released, planned = _pair()
    for angle in (.1, -math.pi/2):
        actual = replace(released, quaternion_xyzw=Rotation.from_euler('x', angle).as_quat())
        result = observe_release(actual, planned, WDH, initial=initial, path=tmp_path / str(angle))
        assert result['reason'] == 'UNSUPPORTED_RELEASE_FACE_OR_TILT'
        assert not result['accepted'] and result['raw'] is None


def test_tall_cuboid_resolves_the_last_visible_edge(tmp_path):
    # At the higher ceiling the outermost column centre falls just 0.1 mm
    # inside the actual +W edge of R08. The native top gate still requires it.
    wdh = (.552, .453, .263)
    released = Transform((-.1459, .08, .1815), (0., 0., 0., 1.))
    planned = replace(released, translation=(-.1459, .08, .1315))
    result = observe_release(released, planned, wdh, inner=(1.2, 1.2, 1.58), path=tmp_path)
    assert result['accepted'], result['reason']
    assert result['coverage']['matched_columns'] == result['coverage']['expected_columns'] == 616


def test_declaration_cannot_discard_a_changed_map_cell(tmp_path, initial):
    volume = replace(initial.volume, states=b'\x02' + initial.volume.states[1:])
    result = observe_release(*_pair(), WDH, initial=replace(initial, volume=volume), path=tmp_path)
    assert result['reason'] == 'DECLARED_EMPTY_SOURCE_REQUIRED'
    assert result['raw'] is None and result['next_query'] is None
