"""Through the installed JSON parser, layer generation and exact admission."""
import pytest

from luggage_packing.continuous_support import CONTINUOUS, support_settings
from test_clearance_columns import client, placements, stacked


def continuous_scene():
    data = stacked()
    data.update(**support_settings(CONTINUOUS), elevation_evidence_digest='d'*64)
    data['supports'][0].update(physical_z_container=.715, source=1, owner_id='old',
        support_valid=True, elevation_evidence_digest='d'*64, plane_rms_m=.001,
        mean_var_z_m2=.000001, tilt_rad=.01, settlement_m=.015, max_settlement_m=.03, layer_id=1)
    return data


def test_canonical_conservative_altitude_and_clipped_support(client):
    data = continuous_scene()
    face, = data['supports']
    other = dict(face, lower=[.12, 0., .725], upper=[.24, .3, .725],
                 physical_z_container=.714, settlement_m=.011, z_container=.725)
    face['upper'][0] = .12
    data['supports'].append(other)
    rows = placements(client, data)['placements']
    assert rows
    for row in rows:
        assert row['layer_id'] == 1 and row['lower'][2] == .73
        assert row['support_ratio'] == pytest.approx(.6)
        assert row['predicted_settlement_interval_m'] == pytest.approx([.015, .016])
        assert row['stack_alternated'] and row['elevation_evidence_digest'] == 'd'*64
    other['layer_id'] = 2
    assert not placements(client, data)['placements']


@pytest.mark.parametrize('fault', ['unknown', 'higher', 'tilt', 'rough', 'step', 'centre',
                                   'stale', 'model', 'forecast', 'missing', 'digest', 'overlap',
                                   'settlement', 'invalid_owner', 'floor_only'])
def test_invalid_physical_support_refused(client, fault):
    data = continuous_scene()
    patch, = data['supports']
    if fault == 'unknown':
        data.pop('clearance_columns')
    elif fault == 'higher':
        data['blocked'] = [dict(lower=[.1, .1, .72], upper=[.12, .12, .74])]
    elif fault == 'tilt':
        patch['tilt_rad'] = .02
    elif fault == 'rough':
        patch['plane_rms_m'] = .004
    elif fault == 'step':
        patch['upper'][0] = .08
        for i in (1, 2):
            data['supports'].append(dict(patch, lower=[.08*i, 0., .73], upper=[.08*(i+1), .3, .73],
                                         physical_z_container=.715+.007*i, settlement_m=.015-.007*i))
    elif fault == 'centre':
        patch['upper'][0] = .16
        data['clearance_columns'][0]['lower'][0] = .16
    elif fault == 'stale':
        patch['support_valid'] = False
    elif fault == 'model':
        patch['source'] = 5
    elif fault == 'forecast':
        patch.update(predicted=True, observed=False)
    elif fault == 'missing':
        data.pop('elevation_evidence_digest')
    elif fault == 'digest':
        patch['elevation_evidence_digest'] = 'e'*64
    elif fault == 'overlap':
        data['supports'].append(patch)
    elif fault == 'settlement':
        patch.update(physical_z_container=.699, settlement_m=.031)
    elif fault == 'invalid_owner':
        patch['owner_id'] = 'other'
    elif fault == 'floor_only':
        patch['floor_only'] = True
    assert not placements(client, data).get('placements')


def test_layer_four_does_not_acquire_bearing_from_renumbered_tops():
    from luggage_decision_tools.input_geometry import continuous_bearing_owners

    def owner(name, bottom):
        return dict(id=name, lower=[0., 0., bottom], upper=[.5, .4, bottom+.25])

    boxes = [owner('base', .53), owner('middle', .79), owner('third', 1.05)]
    assert continuous_bearing_owners(boxes, .53) == {'base', 'middle'}
    assert continuous_bearing_owners(boxes[1:], .53) == set()
