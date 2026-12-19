"""Non-contact coverage at the C++ process boundary."""
import json
import subprocess

import pytest
from ament_index_python.packages import get_package_prefix

from test_cpp_geometry_controls import BOX_DIRECTION, PATCH_DIRECTION, box, pose, scene


@pytest.fixture
def client():
    return get_package_prefix("luggage_decision_core") + "/lib/luggage_decision_core/decision_core_cli"


def placements(client, data):
    job = dict(operation="placements", scene=data, box=box(bearing_direction=dict(BOX_DIRECTION)))
    result = subprocess.run([client], input=json.dumps(job)+"\n", text=True,
                            capture_output=True, check=True, timeout=15)
    return json.loads(result.stdout.splitlines()[-1])


def stacked():
    data = scene()
    data.update(identity='a'*64, surface_pitch_m=.02, surface_origin_xy=[0., 0.],
                min_support_ratio=.6, cargo_scene_sha256='b'*64)
    data['hull']['upper'][:2] = [.4, .3]
    data['supports'] = [dict(lower=[0., 0., .73], upper=[.24, .3, .73],
                             z_container=.73, observed=True, authority=data['identity'],
                             measured_direction=dict(PATCH_DIRECTION))]
    data['placed'] = [dict(id='old', lower=[0., 0., .53], upper=[.4, .3, .72],
                           collision=dict(pose=pose(.2, .15, .625), dimensions=[.4, .3, .19],
                                          version=3, digest='c'*64))]
    data['clearance_columns'] = [dict(lower=[.24, 0., .73], upper=[.4, .3, .73],
                                      authority=data['identity'])]
    return data


def test_clearance_never_creates_contact_or_proposals(client):
    data = stacked()
    rows = placements(client, data)['placements']
    assert rows
    for row in rows:
        assert row['support_ratio'] == pytest.approx(.6)
        assert row['support_authority'] == data['identity'] + ';'
    data['supports'][0]['upper'][0] = .22
    data['clearance_columns'][0]['lower'][0] = .22
    assert not placements(client, data)['placements']
    data['supports'] = []
    assert not placements(client, data)['placements']


@pytest.mark.parametrize('case', ['missing', 'above', 'blocker', 'cargo', 'unproven'])
def test_contact_alone_does_not_authorize_a_hole(client, case):
    data = stacked()
    patch = data['clearance_columns'][0]
    if case == 'missing':
        patch['lower'][0] += .02
    elif case == 'above':
        patch['lower'][2] = patch['upper'][2] = .75
    elif case == 'blocker':
        data['blocked'] = [dict(lower=[.25, .1, .74], upper=[.26, .2, .75])]
    elif case == 'cargo':
        data['placed'][0]['collision']['dimensions'][2] = .24
    else:
        del data['clearance_columns']
    assert not placements(client, data).get('placements')


@pytest.mark.parametrize('case', ['identity', 'grid', 'model', 'scene', 'threshold', 'unrelated'])
def test_invalid_clearance_authority_fails_closed(client, case):
    data = stacked()
    if case == 'identity':
        data['clearance_columns'][0]['authority'] = 'd'*64
    elif case == 'grid':
        data['clearance_columns'][0]['lower'][0] = .241
    elif case == 'model':
        data['placed'] = []
    elif case == 'unrelated':
        data['placed'][0]['collision']['pose'] = pose(1., 1., .625)
    elif case == 'threshold':
        data['min_support_ratio'] = .59
    else:
        del data['cargo_scene_sha256']
    assert placements(client, data)['status'] == 'INPUT_INVALID'


def test_settled_top_only_relaxes_its_own_projection(client):
    data = stacked()
    old = data['placed'][0]
    old.update(lower=[0., 0., .79], upper=[.4, .3, 1.04])
    old['collision'].update(pose=pose(.2, .15, .915), dimensions=[.4, .3, .25])
    top = data['supports'][0]
    top['lower'][2] = top['upper'][2] = top['z_container'] = 1.03
    column = data['clearance_columns'][0]
    column['lower'][2] = column['upper'][2] = 1.05
    rows = placements(client, data)['placements']
    assert rows and all(row['stack_alternated'] and row['directed_yaw_deg'] == 0
                        and row['support_ratio'] == pytest.approx(.6) for row in rows)
    column['lower'][0] += .02
    assert not placements(client, data)['placements']
    column['lower'][0] -= .02
    data['blocked'] = [dict(lower=[.25, .1, 1.03], upper=[.26, .2, 1.05])]
    assert not placements(client, data)['placements']
