"""Optical S3/S5 controls on the full-sized S0 grid. No ROS node or robot."""
from collections import Counter
from dataclasses import replace
from hashlib import sha256
import json
import math
import os
from pathlib import Path

import numpy as np
import pytest

from luggage_description.placement_rotation import PlacementRotation
from luggage_planning.placement_prior.contracts import Transform
from g10_planes.elevation.held_fixture import build_observer
from g10_planes.elevation.held_views import observe_support, observe_placed, support_calibration
from g10_planes.integration.support.workload import sizes


PADS = {
    'standard': (('A', (-.20, -.38, .56, .14), .25975),),
    'carryon': (('A', (-.02, -.42, .42, -.16), .25975),
                ('B', (-.02, -.08, .42, .18), .25975)),
}


@pytest.fixture(scope='module')
def setup(tmp_path_factory):
    root = (Path(os.environ['HELD_VIEWS_OUT']) if 'HELD_VIEWS_OUT' in os.environ
            else tmp_path_factory.mktemp('views'))
    root.mkdir(exist_ok=True)
    binary = os.environ.get('S1_OBSERVER') or build_observer(root/'observe_windows')
    cases = {}
    for name, pads in PADS.items():
        snapshot, evidence, frames = observe_support(root/name, binary, pads=pads)
        position, yaw = ((.18, -.12, .40), 0.) if name == 'standard' else ((.20, -.12, .385), math.pi/2)
        target = Transform(position, PlacementRotation(yaw, False).quaternion())
        released = replace(target, translation=(*position[:2], position[2]+.05))
        kwargs = dict(initial=snapshot, frames=frames, pads=pads, binary=binary,
                      release_ns=1_000_000_000, settled_ns=2_000_000_000)
        cases[name] = (released, target, sizes()[name]), kwargs, evidence
    return root, cases


@pytest.mark.parametrize('name', PADS)
def test_measured_support(setup, name):
    root, cases = setup
    _, kwargs, evidence = cases[name]
    initial = kwargs['initial']
    assert evidence.current(initial, support_calibration(PADS[name]).digest)
    assert [f['stamp_ns'] for f in kwargs['frames']] == [100_000_000, 200_000_000, 300_000_000]
    count = {'A': 988} if name == 'standard' else {'A': 286, 'B': 286}
    assert Counter(l.instance_id for l in evidence.layers if l.qualified) == count
    assert all((l.low_z_container, l.high_z_container) == pytest.approx((.25925, .26025))
               and l.views == 2 and l.acquisitions == 3 for l in evidence.layers)
    native = np.fromfile(root/name/'0/states.bin', 'u1').reshape(79, 60, 60)
    sources = np.fromfile(root/name/'0/sources.bin', 'u1').reshape(native.shape)
    mask = (sources == 2) & (np.arange(79)[:, None, None] < 12) & (native[12] == 2)
    assert mask.sum() == 12*sum(count.values())
    assert initial.volume.states == np.where(mask, 0, native).tobytes()
    assert initial.volume.evidence_sources == np.where(mask, 0, sources).tobytes()


@pytest.mark.parametrize('name', PADS)
def test_full_target_and_overlap(setup, name):
    root, cases = setup
    args, kwargs, _ = cases[name]
    path = root/f'{name}-placed'
    result = observe_placed(*args, **kwargs, path=path)
    assert result['accepted'] and result['overlap_rejected'], result['reason']
    assert set(result['contact']['area_m2']) == {pad[0] for pad in PADS[name]}
    assert result['contact']['ratio'] == pytest.approx(1. if name == 'standard' else .47/.55)
    assert result['truth']['settled_container']['translation'][2] == pytest.approx(.25975 + args[2][2]/2)
    assert result['before']['observed_revision'] == 3 and result['after']['observed_revision'] == 5
    assert result['before']['epoch'] == result['after']['epoch']
    assert result['before']['content_sha256'] != result['after']['content_sha256']
    assert result['records']['observed_release.json']['source'] == result['after']
    coverage = result['coverage']
    assert coverage['observed_ratio'] == coverage['min_observed_ratio'] == 1.
    assert coverage['matched_columns'] == coverage['expected_columns'] > 0
    assert result['empty_query']['accepted']
    assert result['next_query']['reason'] == 'edge_occupied_overlap'
    assert result['next_query']['penetration_columns'] > 0
    assert result['next_query']['content_sha256'] == result['after']['content_sha256']
    assert sha256((path/'frame.json').read_bytes()).hexdigest() == result['raw']['frame_sha256']
    # Independently check both exposures have new top returns in every cell of
    # the 80 mm two-pad gap. A source timestamp alone cannot satisfy this.
    for i, receipt in enumerate(result['receipts']):
        assert receipt['input_stamp_ns'] >= kwargs['settled_ns'] > kwargs['release_ns']
        raw = (path/'replay/1'/f'{i}.json').read_bytes()
        assert receipt['frame_sha256'] == sha256(raw).hexdigest()
        if name == 'carryon':
            frame = json.loads(raw)
            p = np.asarray(frame['points_m'])
            top = p[np.abs((frame['transform']['translation'][2] - p[:, 2]) - .50975) < 1e-9]
            xy = np.floor((top[:, :2]*[1., -1.] + .6)/.02).astype(int)
            assert {(x, y) for x in range(30, 50) for y in range(22, 26)} <= set(map(tuple, xy))
    sources = np.fromfile(path/'sources.bin', 'u1')
    states = np.fromfile(path/'states.bin', 'u1')
    native = np.fromfile(path/'native_states.bin', 'u1')
    assert not (sources == 2).any()
    assert result['withdrawn_declared_cells'] > 0 and result['withdrawn_sensor_free_cells'] > 0
    assert np.array_equal(native == 2, states == 2)
    assert np.all(sources[states == 2] == 1)
    assert np.all(states[states != native] == 0)


@pytest.mark.parametrize('name', PADS)
def test_one_frame_cannot_reverse_three_prior_misses(setup, name):
    root, cases = setup
    args, kwargs, _ = cases[name]
    result = observe_placed(*args, **kwargs, path=root/f'{name}-first-only', fault='one_frame')
    assert not result['accepted'] and result['reason'] == 'POST_RELEASE_TARGET_NOT_OBSERVED'
    assert 0 < result['coverage']['observed_ratio'] < 1.
    assert result['next_query'] is None and result['receipt']['hit_keys'] > 0


@pytest.mark.parametrize('fault', ['before_settle', 'occluded'])
def test_unusable_observation(setup, fault):
    root, cases = setup
    args, kwargs, _ = cases['carryon']
    result = observe_placed(*args, **kwargs, path=root/fault, fault=fault)
    assert not result['accepted'] and not result['overlap_rejected'] and result['next_query'] is None
    if fault == 'before_settle':
        assert result['reason'] == 'POST_RELEASE_OBSERVATION_NOT_EVALUATED'
        assert result['after']['last_integrated_stamp_ns'] < kwargs['settled_ns']
    else:
        assert result['reason'] == 'POST_RELEASE_TARGET_NOT_OBSERVED'
        assert result['coverage']['observed_ratio'] < 1.


def test_release_feedback_and_owner_inputs_are_bound(setup):
    root, cases = setup
    args, kwargs, _ = cases['carryon']
    released, target, wdh = args
    off_pad = replace(released, translation=(.2, .25, released.translation[2]))
    result = observe_placed(off_pad, target, wdh, **kwargs, path=root/'off-pad')
    assert not result['accepted'] and result['reason'] == 'MISSING_PHYSICAL_PAD_CONTACT'
    result = observe_placed(*args, **dict(kwargs, frames=kwargs['frames'][:2]), path=root/'partial')
    assert not result['accepted'] and result['reason'] == 'SUPPORT_FRAME_MISMATCH'
    with pytest.raises(ValueError, match='INVALID_SUPPORT_GEOMETRY'):
        support_calibration((PADS['standard'][0], PADS['carryon'][1]))
