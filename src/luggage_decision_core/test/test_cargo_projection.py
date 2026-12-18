"""Regression for registered cargo at the installed placement boundary."""
import math

import pytest

from test_cpp_geometry_controls import BOX_DIRECTION, PATCH_DIRECTION, box, core, placements, pose, scene


def measured_box(*args, **kwargs):
    # Raised measured bearings admit only the measured anti-parallel yaw.
    return box(*args, bearing_direction=dict(BOX_DIRECTION), **kwargs)


def raised_scene():
    data = scene()
    data['supports'] = [dict(lower=[.4,.3,.78], upper=[.8,.6,.78], z_container=.78,
                             observed=True, authority='independent-top',
                             measured_direction=dict(PATCH_DIRECTION))]
    data['placed'] = [dict(id='retained', lower=[.4,.3,.53], upper=[.8,.6,.78],
                           collision=dict(pose=pose(.6,.45,.655), dimensions=[.4,.3,.25],
                                          version=2, digest='f'*64))]
    return data


def test_retained_envelope_owns_volume_not_nominal_top(core):
    data = raised_scene()
    assert placements(core, data, measured_box())['placements']
    data['placed'][0]['collision']['dimensions'][2] += .02
    assert not placements(core, data, measured_box())['placements']


def test_release_envelope_does_not_clip_retained_neighbor(core):
    data = raised_scene()
    data['placed'].append(dict(id='neighbor', lower=[.81,.3,.53], upper=[1.,.6,1.2],
                               collision=dict(pose=pose(.898,.45,.865), dimensions=[.2,.3,.67],
                                              version=3, digest='a'*64)))
    assert not placements(core, data, measured_box())['placements']


def test_rotated_corner_uses_oriented_box(core):
    data = raised_scene()
    data['placed'].append(dict(id='diagonal',lower=[.745,.545,.53],upper=[1.115,.915,1.],
                               collision=dict(pose=pose(.93,.73,.8,-math.pi/4),
                                              dimensions=[.44,.08,.4],version=1,digest='b'*64)))
    assert placements(core, data, measured_box())['placements']
    data['placed'][-1]['collision']['pose']=pose(.93,.73,.8,math.pi/4)
    assert not placements(core, data, measured_box())['placements']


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
    item = measured_box()
    assert placements(core, data, item)['placements']
    for contact in item['contacts']:
        contact['collision_dimensions_wdh'] = [.44,.30,.20]
        contact['tool_from_collision_box'] = pose(-contact['box_from_tool']['translation'][0],0.,-.17)
    assert not placements(core, data, item)['placements']


@pytest.mark.parametrize('offset,count', [(0., 2), (.01, 1)])
def test_only_whole_cells_survive_lookahead(core, offset, count):
    data = scene()
    data.update(surface_pitch_m=.02, surface_origin_xy=[offset, offset])
    data['hull']['upper'][:2] = [.4, .3]
    data['supports'][0]['upper'][:2] = [.4, .3]
    items = [measured_box(str(i)) for i in range(2)]
    rows = core.call(dict(operation='select', scene=data, boxes=items))['selections']
    assert rows and {row['predicted_count'] for row in rows} == {count}
    assert all(row['placement']['support_authority'] == 'fixture-floor-observation;' for row in rows)


def test_hypothetical_keeps_collision_box_above_nominal_top(core):
    data = scene()
    data.update(surface_pitch_m=.02, surface_origin_xy=[0., 0.])
    data['hull']['upper'][:2] = [.4, .3]
    data['supports'][0]['upper'][:2] = [.4, .3]
    items = [measured_box(str(i)) for i in range(2)]
    for item in items:
        for contact in item['contacts']:
            contact['collision_dimensions_wdh'] = [.4,.3,.22]
            contact['tool_from_collision_box'] = pose(-contact['box_from_tool']['translation'][0],0.,-.17)
    rows = core.call(dict(operation='select', scene=data, boxes=items))['selections']
    assert rows and {row['predicted_count'] for row in rows} == {1}


@pytest.mark.parametrize('noise', [-2.22e-16, 0., 2.22e-16])
@pytest.mark.parametrize('wrist,expected', [(0., 180), (math.pi, 0)])
def test_rotation_tie_uses_tool_axis_in_opening_frame(core, noise, wrist, expected):
    data = scene()
    data['hull']['upper'][:2] = [.4, .3]
    data['supports'][0]['upper'][:2] = [.4, .3]
    item = box()
    item['contacts'] = [dict(item['contacts'][0], offset_box_m=[noise, 0., .1],
                             box_from_tool=pose(noise, 0., .17, wrist))]
    rows = core.call(dict(operation='select', scene=data, boxes=[item]))['selections']
    assert [p['placement']['directed_yaw_deg'] for p in rows] == [expected, 180-expected]


@pytest.mark.parametrize('center,expected', [(1.303, .53), (1.6, 1.10)])
def test_equal_volume_does_not_reward_stacking_across_opening_center(core, center, expected):
    data = scene()
    data.update(surface_pitch_m=.02, surface_origin_xy=[0., 0.], opening_center_z=center)
    data['supports'] = [
        dict(lower=[0.,0.,1.10], upper=[.4,.3,1.10], z_container=1.10,
             observed=True, authority='upper', measured_direction=dict(PATCH_DIRECTION)),
        dict(lower=[.70,0.,.53], upper=[1.10,.3,.53], z_container=.53,
             observed=True, authority='floor')]
    data['placed'] = [dict(id='retained',lower=[0.,0.,.53],upper=[.4,.3,1.10])]
    items = [measured_box(str(i), (.4,.3,.25)) for i in range(2)]
    rows = core.call(dict(operation='select', scene=data, boxes=items))['selections']
    assert rows[0]['predicted_count'] == 2
    assert rows[0]['placement']['lower'][2] == pytest.approx(expected)
    admitted = placements(core, data, items[0])['placements']
    assert {p['lower'][2] for p in admitted} == {.53, 1.10}
    data['supports'] = data['supports'][:1]
    high = core.call(dict(operation='select', scene=data, boxes=items))['selections']
    assert high and high[0]['placement']['lower'][2] == pytest.approx(1.10)


def test_last_box_does_not_exhaust_guides_on_high_entrance_first(core):
    data = scene()
    data.update(surface_pitch_m=.02, surface_origin_xy=[0., 0.], opening_center_z=1.303)
    data['supports'] = [
        dict(lower=[0.,0.,1.10], upper=[.4,.3,1.10], z_container=1.10,
             observed=True, authority='upper', measured_direction=dict(PATCH_DIRECTION)),
        dict(lower=[.70,0.,.83], upper=[1.20,.4,.83], z_container=.83,
             observed=True, authority='lower', measured_direction=dict(PATCH_DIRECTION))]
    data['placed'] = [
        dict(id='front',lower=[0.,0.,.53],upper=[.4,.3,1.10]),
        dict(id='rear',lower=[.70,0.,.53],upper=[1.20,.4,.83])]
    item = measured_box('last', (.4,.3,.25))
    rows = core.call(dict(operation='select', scene=data, boxes=[item]))['selections']
    assert rows[0]['placement']['lower'][2] == pytest.approx(.83)
    assert {p['lower'][2] for p in placements(core, data, item)['placements']} == {.83, 1.10}
