"""Separate physical contact from post-release column evidence."""
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix

from luggage_decision_tools.core_client import CoreClient
from luggage_description.operation_ratios import OperationRatios, replay_ratios
from test_cpp_geometry_controls import BOX_DIRECTION, box
from test_clearance_columns import stacked


@pytest.mark.parametrize('support,coverage', [(.6, .6), (.8, .6), (.6, .8), (.8, .8), (.7, .7)])
def test_seven_tenths(tmp_path, support, coverage):
    policy = OperationRatios(support, coverage)
    # A 28 x 30 cm patch can carry at most 70% of the 40 x 30 cm box.
    geometry = stacked()
    geometry['supports'][0]['upper'] = [.28,.3,.73]
    geometry['clearance_columns'][0]['lower'][0] = .28
    geometry['min_support_ratio'] = policy.min_support_ratio
    with CoreClient(Path(get_package_prefix('luggage_decision_core')).parent, tmp_path/'core') as core:
        result = core.call(dict(operation='placements', scene=geometry,
                                box=box(bearing_direction=dict(BOX_DIRECTION))))
    assert bool(result['placements']) == (support <= .7), result
    if result['placements']:
        assert max(p['support_ratio'] for p in result['placements']) == pytest.approx(.7)


@pytest.mark.parametrize('invalid', [.59, 1.01, float('nan'), float('inf'), True])
def test_invalid_ratios_rejected_even_when_overridden(invalid):
    from luggage_description.operation_defaults import resolve_operation
    for key in ('min_support_ratio', 'post_place_min_coverage_ratio'):
        with pytest.raises(ValueError):
            resolve_operation('/share', {key:invalid}, {key:1.})


def test_legacy_and_new_replay_are_distinct():
    old = dict(resolved={'min_support_ratio':'0.8'})
    assert replay_ratios(old) == OperationRatios(.6,.8)
    policy = OperationRatios(.8,.6)
    new = dict(resolved={'min_support_ratio':'0.8','post_place_min_coverage_ratio':'0.6'},
               operation_ratios_sha256=policy.digest)
    assert replay_ratios(new) == policy
    new['resolved']['min_support_ratio'] = '.6'
    with pytest.raises(ValueError, match='RATIO'):
        replay_ratios(new)
