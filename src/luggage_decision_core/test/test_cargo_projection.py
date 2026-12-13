"""Regression for registered cargo at the installed placement boundary."""
import math

import pytest

from test_cpp_geometry_controls import box, core, placements, pose, scene


def raised_scene():
    data = scene()
    data['supports'] = [dict(lower=[.4,.3,.78], upper=[.8,.6,.78], z_container=.78,
                             observed=True, authority='independent-top')]
    data['placed'] = [dict(id='retained', lower=[.4,.3,.53], upper=[.8,.6,.78],
                           collision=dict(pose=pose(.6,.45,.655), dimensions=[.4,.3,.25],
                                          version=2, digest='f'*64))]
    return data


def test_retained_envelope_owns_volume_not_nominal_top(core):
    data = raised_scene()
    assert placements(core, data)['placements']
    data['placed'][0]['collision']['dimensions'][2] += .02
    assert not placements(core, data)['placements']


def test_release_envelope_does_not_clip_retained_neighbor(core):
    data = raised_scene()
    data['placed'].append(dict(id='neighbor', lower=[.81,.3,.53], upper=[1.,.6,1.2],
                               collision=dict(pose=pose(.898,.45,.865), dimensions=[.2,.3,.67],
                                              version=3, digest='a'*64)))
    assert not placements(core, data)['placements']


def test_rotated_corner_uses_oriented_box(core):
    data = raised_scene()
    data['placed'].append(dict(id='diagonal',lower=[.745,.545,.53],upper=[1.115,.915,1.],
                               collision=dict(pose=pose(.93,.73,.8,-math.pi/4),
                                              dimensions=[.44,.08,.4],version=1,digest='b'*64)))
    assert placements(core, data)['placements']
    data['placed'][-1]['collision']['pose']=pose(.93,.73,.8,math.pi/4)
    assert not placements(core, data)['placements']


@pytest.mark.parametrize('key', ['version', 'digest', 'dimensions', 'pose'])
def test_incomplete_registered_record_is_not_a_legacy_box(core, key):
    data = raised_scene()
    del data['placed'][0]['collision'][key]
    assert placements(core, data)['status']=='INPUT_INVALID'


def test_conservative_payload_at_release_hits_neighbor(core):
    data = raised_scene()
    data['placed'].append(dict(id='neighbor', lower=[.81,.3,.53], upper=[1.,.6,1.2],
                               collision=dict(pose=pose(.91,.45,.865), dimensions=[.2,.3,.67],
                                              version=1,digest='a'*64)))
    item = box()
    assert placements(core, data, item)['placements']
    for contact in item['contacts']:
        contact['collision_dimensions_wdh'] = [.44,.30,.20]
        contact['tool_from_collision_box'] = pose(-contact['box_from_tool']['translation'][0],0.,-.17)
    assert not placements(core, data, item)['placements']
