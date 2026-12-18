"""Directed-stack gate through the installed C++ JSON boundary (stack-margin-01 P1.3)."""
import math
import os
from pathlib import Path

import pytest

from luggage_decision_tools.core_client import CoreClient

ROOT = Path(__file__).resolve().parents[3]


def pose(x=0., y=0., z=0., yaw=0.):
    return dict(translation=[x, y, z],
                quaternion_xyzw=[0., 0., math.sin(yaw / 2), math.cos(yaw / 2)])


def direction(yaw=0., kind='body_slope', uncertainty=0.02):
    return dict(yaw_rad=yaw, kind=kind, uncertainty_rad=uncertainty,
                confidence=0.9)


def scene(patch_direction=None):
    supports = [
        dict(lower=[-0.745, -0.985, 0.53], upper=[0.745, 0.985, 0.53],
             z_container=0.53, observed=True, authority='floor-evidence'),
        dict(lower=[-0.65, -0.75, 0.78], upper=[-0.15, -0.35, 0.78],
             z_container=0.78, observed=True, authority='measured-top'),
    ]
    if patch_direction is not None:
        supports[1]['measured_direction'] = patch_direction
    return dict(identity='stack-direction-fixture', frame='container_absolute',
                world_from_container=pose(2., -1., .3, math.pi / 2),
                hull=dict(lower=[-.745, -.985, .53], upper=[.745, .985, 2.01]),
                hull_planes=[], blocked=[],
                placed=[dict(id='lower',
                             lower=[-0.65, -0.75, 0.53],
                             upper=[-0.15, -0.35, 0.78])],
                supports=supports)


def box(bearing=None):
    item = dict(id='upper', dimensions_wdh=[.5, .4, .25],
                world_from_pick_box=pose(-1., 0., .8),
                contacts=[dict(offset_box_m=[0., 0., .125],
                               box_from_tool=pose(0., 0., .195),
                               contact_point_tool_m=[0., 0., -.07],
                               observation_id='fixture-contact-0')])
    if bearing is not None:
        item['bearing_direction'] = bearing
    return item


@pytest.fixture
def core(tmp_path):
    prefix = ROOT / 'install'
    executable = prefix / 'luggage_decision_core/lib/luggage_decision_core/decision_core_cli'
    if not executable.exists():
        pytest.skip('decision_core_cli not built in this worktree')
    # This worktree's own library must win over any sourced underlay.
    library_path = os.environ.get('LD_LIBRARY_PATH', '')
    for candidate in (str(ROOT / 'install/luggage_decision_core/lib'),
                      str(ROOT / 'build/luggage_decision_core')):
        if candidate not in library_path.split(':'):
            library_path = candidate + ':' + library_path
    os.environ['LD_LIBRARY_PATH'] = library_path
    with CoreClient(prefix, tmp_path / 'core') as client:
        yield client


def raised_placements(result):
    return [p for p in result['placements'] if p['lower'][2] == 0.78]


def test_alternating_yaw_is_the_only_raised_candidate(core):
    request = dict(operation='placements', scene=scene(direction(0.)),
                   box=box(direction(math.pi - 0.01)))
    result = core.call(request)
    assert result['status'] != 'INPUT_INVALID', result
    raised = raised_placements(result)
    assert raised, result
    assert len(raised) == 1, raised
    assert raised[0]['directed_yaw_deg'] == 0
    assert raised[0]['stack_alternated'] is True
    # Floor candidates stay untouched by the raised measured bearing.
    floor = [p for p in result['placements'] if p['lower'][2] == 0.53]
    assert floor
    assert all('stack_alternated' not in p for p in floor)


def test_unmeasured_bearing_refuses_raised_candidates(core):
    # Without measured end direction there is no silent undirected stacking:
    # the raised bearing admits nothing while the floor layer stays open.
    request = dict(operation='placements', scene=scene(),
                   box=box(direction(math.pi - 0.01)))
    result = core.call(request)
    assert result['status'] != 'INPUT_INVALID', result
    assert not raised_placements(result), result['placements']
    floor = [p for p in result['placements'] if p['lower'][2] == 0.53]
    assert floor
    assert all('stack_alternated' not in p for p in floor)


def test_measured_bearing_refuses_carrier_without_direction(core):
    result = core.call(dict(operation='placements', scene=scene(direction(0.)),
                            box=box()))
    assert result['status'] != 'INPUT_INVALID', result
    assert not raised_placements(result), result['placements']
    assert [p for p in result['placements'] if p['lower'][2] == 0.53]


def test_parallel_yaw_is_refused_and_flipped_yaw_certified(core):
    # Body direction nearly along +x: yaw 0 keeps the wheel ends parallel
    # (refused); yaw 180 is the measured anti-parallel alternation.
    result = core.call(dict(operation='placements',
                            scene=scene(direction(0.)),
                            box=box(direction(0.01))))
    assert result['status'] != 'INPUT_INVALID', result
    raised = raised_placements(result)
    assert {p['directed_yaw_deg'] for p in raised} == {180}
    assert all(p['stack_alternated'] is True for p in raised)


def test_unknown_direction_kind_is_rejected_at_the_boundary(core):
    result = core.call(dict(operation='placements',
                            scene=scene(direction(kind='top_axis')),
                            box=box(direction(math.pi - 0.01))))
    assert result['status'] == 'INPUT_INVALID'
    assert 'UNSUPPORTED_MEASURED_DIRECTION_KIND' in result['reason']


def test_carrier_yaw_out_of_range_is_rejected(core):
    result = core.call(dict(operation='placements', scene=scene(direction(0.)),
                            box=box(direction(-math.pi))))
    assert result['status'] == 'INPUT_INVALID'
    assert 'DIRECTION_YAW_OUT_OF_RANGE' in result['reason']
