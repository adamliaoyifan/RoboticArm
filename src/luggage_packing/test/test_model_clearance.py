"""A retained box can explain a column without supplying any contact."""
from dataclasses import replace
import json

import numpy as np
import pytest

from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_description.payload_geometry.phase_geometry import carried_geometry, PlacedGeometry
from luggage_packing.placement_volume_query import KnownFreeVolume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from test_placement_query import observed_map


def example():
    surface, data = observed_map()
    surface['observer_source'] = dict(epoch='1', map_revision=3, content_sha256='a'*64)
    attachment = freeze_geometry((.08, .12, .095), (0., 0., -.0475), (0., 0., 0., 1.),
                                 EnvelopeLimits(0., (0., 0., 0.), (0., 0.), 0.))
    box = carried_geometry(attachment, object_id='cargo1', measurement_id='measurement1')
    retained = box.retain_after_release('release_pending').retain_after_release('placed_retained')
    model = PlacedGeometry(retained, 'container_link', (.06, 0., .5775), (0., 0., 0., 1.))
    states = np.ones((20, 20, 20), dtype=np.uint8)
    sources = states.copy()
    states[4, 7:13, 5:11] = 2
    states[:5, 7:13, 11:15] = 2
    sources[:5, 7:13, 11:15] = 5
    for y in range(7, 13):
        for x in range(5, 11):
            surface['state'][x][y] = 'occupied'
            surface['height'][x][y] = .10
        for x in range(11, 15):
            surface['confidence'][x][y] = 'geometry'
    data.update(observer_source=surface['observer_source'], states=states.tobytes(),
                evidence_sources=sources.tobytes(), active=(True,)*states.size,
                cargo_geometry_json=(json.dumps(model.record()),))
    return surface, data, model


def verdict(surface, data):
    gate = SelectedPoseAdmission(surface, (.20, .12, .10), volume_verifier=KnownFreeVolume(data))
    return gate.explain(gate.candidate((0., 0., .68), 0.))


def test_exactly_sixty_percent_and_no_model_contact():
    surface, data, _ = example()
    result = verdict(surface, data)
    assert result['accepted'] and result['model_clearance_columns'] == 24
    assert result['support_ratio'] == pytest.approx(.6)
    surface['height'][5][7] = .08
    assert verdict(surface, data)['reason'] == 'insufficient_support'


@pytest.mark.parametrize('case', ['unknown', 'declared', 'inactive', 'unmeasured',
                                  'pending', 'blocking_hit', 'stale', 'wrong_grid'])
def test_unproven_column_or_wrong_snapshot_cannot_cover_the_gap(case):
    surface, data, model = example()
    index = 7*20+11
    states, sources = bytearray(data['states']), bytearray(data['evidence_sources'])
    if case == 'unknown':
        states[index] = sources[index] = 0
    elif case == 'declared':
        states[index], sources[index] = 1, 4
    elif case == 'inactive':
        data['active'] = [i != index for i in range(len(states))]
    elif case == 'unmeasured':
        surface['state'][11][7] = 'unknown'
    elif case == 'pending':
        pending = replace(model, geometry=replace(model.geometry, phase='release_pending'))
        data['cargo_geometry_json'] = (json.dumps(pending.record()),)
    elif case == 'blocking_hit':
        states[index+5*400] = 2
    else:
        if case == 'stale':
            data['observer_source'] = dict(data['observer_source'], map_revision=4)
        else:
            data['origin_xy'][0] += .001
        with pytest.raises(ValueError, match='CLEARANCE_SNAPSHOT_MISMATCH'):
            verdict(surface, data)
        return
    data.update(states=bytes(states), evidence_sources=bytes(sources))
    assert not verdict(surface, data)['accepted']
