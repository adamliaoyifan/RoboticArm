"""M1/M3/M8 through the installed C++ JSON boundary, including negative inputs."""
import copy
import math
from pathlib import Path
import pytest
from ament_index_python.packages import get_package_prefix
from luggage_decision_tools.core_client import CoreClient


def pose(x=0., y=0., z=0., yaw=0.):
    return dict(translation=[x,y,z],quaternion_xyzw=[0.,0.,math.sin(yaw/2),math.cos(yaw/2)])


# Fixture direction evidence for scenes that stack on a raised measured
# bearing: the patch carries the lower box's measured end direction (yaw 0)
# and the incoming box carries its own (yaw pi), so yaw-0 candidates are the
# measured anti-parallel alternation.
PATCH_DIRECTION = dict(yaw_rad=0., kind='body_slope', uncertainty_rad=.01, confidence=.9)
BOX_DIRECTION = dict(yaw_rad=math.pi, kind='body_slope', uncertainty_rad=.01, confidence=.9)


def scene():
    return dict(identity='fixture-observed-001',frame='container_absolute',
        world_from_container=pose(2.,-1.,.3,math.pi/2),
        hull=dict(lower=[0.,0.,.53],upper=[1.5,1.,2.01]),hull_planes=[],placed=[],blocked=[],
        supports=[dict(lower=[0.,0.,.53],upper=[1.5,1.,.53],z_container=.53,
                       observed=True,authority='fixture-floor-observation')])


def box(box_id='box', dimensions=(.4,.3,.2), bearing_direction=None):
    item=dict(id=box_id,dimensions_wdh=list(dimensions),world_from_pick_box=pose(-1.,0.,.8),
        contacts=[dict(offset_box_m=[u,0.,dimensions[2]/2],
                       box_from_tool=pose(u,0.,dimensions[2]/2+.07),
                       contact_point_tool_m=[0.,0.,-.07],
                       observation_id='fixture-contact-'+str(u)) for u in [0.,.08,-.08]])
    if bearing_direction is not None:
        item['bearing_direction']=bearing_direction
    return item


@pytest.fixture
def core(tmp_path):
    prefix=Path(get_package_prefix('luggage_decision_core')).parent
    assert prefix == Path(__file__).resolve().parents[3] / 'install-cpp-joint-mvp'
    with CoreClient(prefix,tmp_path/'core') as client:
        yield client


def placements(core, geometry=None, item=None):
    return core.call(dict(operation='placements',scene=geometry or scene(),box=item or box()))


def test_m1_four_directed_yaws_and_bound_pick_release(core):
    result=placements(core)
    assert {p['directed_yaw_deg'] for p in result['placements']}=={0,90,180,270}
    from scipy.spatial.transform import Rotation
    import numpy as np
    def matrix(p):
        result=np.eye(4);result[:3,:3]=Rotation.from_quat(p['quaternion_xyzw']).as_matrix()
        result[:3,3]=p['translation'];return result
    for p in result['placements']:
        for b in p['bindings']:
            binding=matrix(b['box_from_tool'])
            assert b['pick_contact_offset_box_m'][2]==.1
            assert b['box_from_tool']['translation'][2]==.17
            np.testing.assert_allclose(matrix(b['world_from_pick_tool']),matrix(box()['world_from_pick_box'])@binding,atol=1e-12)
            np.testing.assert_allclose(matrix(b['world_from_release_tool']),matrix(scene()['world_from_container'])@matrix(p['container_from_box'])@binding,atol=1e-12)
        extent=[p['upper'][i]-p['lower'][i] for i in range(3)]
        assert extent==pytest.approx([.4,.3,.2] if p['directed_yaw_deg'] in [0,180] else [.3,.4,.2])


def test_m3_wall_flush_invalid_envelopes_do_not_exhaust_region_capacity(core):
    item=box()
    for contact in item['contacts']:
        contact['collision_dimensions_wdh']=[.44,.34,.2]
        contact['tool_from_collision_box']=pose(-contact['box_from_tool']['translation'][0],0.,-.17)
    result=placements(core,item=item)
    assert result['placements']
    assert all(p['bindings'] for p in result['placements'])
    assert {p['directed_yaw_deg'] for p in result['placements']}=={0,90,180,270}


@pytest.mark.parametrize('mutation', ['negative_size','flip','identity','frame','quaternion','contact','orientation'])
def test_m1_invalid_input_refusal(core,mutation):
    geometry,item=scene(),box()
    if mutation=='negative_size': item['dimensions_wdh'][0]=-.1
    elif mutation=='flip': item['world_from_pick_box']['quaternion_xyzw']=[1.,0.,0.,0.]
    elif mutation=='identity': geometry['identity']=''
    elif mutation=='frame': geometry['frame']='floor_relative'
    elif mutation=='quaternion': item['world_from_pick_box']['quaternion_xyzw']=[0.,0.,0.,2.]
    elif mutation=='contact': item['contacts'][0]['offset_box_m'][2]=0.
    elif mutation=='orientation': item['orientation_class']='hwd'
    assert placements(core,geometry,item)['status']=='INPUT_INVALID'


def test_m3_floor_upper_and_floor_rebind_independent_of_source(core):
    geometry=scene()
    geometry['placed']=[dict(id='old',lower=[0.,0.,.53],upper=[.6,.5,.73])]
    geometry['supports'].insert(0,dict(lower=[0.,0.,.73],upper=[.6,.5,.73],z_container=.73,
                                      observed=True,authority='observed-upper',
                                      measured_direction=dict(PATCH_DIRECTION)))
    before=copy.deepcopy(geometry)
    result=placements(core,geometry,item=box(bearing_direction=dict(BOX_DIRECTION)))
    assert {round(p['lower'][2],6) for p in result['placements']}=={.53,.73}
    assert geometry==before
    assert any(p['support_authority']=='observed-upper;' for p in result['placements'])


@pytest.mark.parametrize('blocked_kind', ['unknown_support','occluded_volume','out_of_bounds'])
def test_m3_unknown_occluded_and_outside_refused(core,blocked_kind):
    geometry,item=scene(),box()
    if blocked_kind=='unknown_support': geometry['supports'][0]['observed']=False
    if blocked_kind=='occluded_volume': geometry['blocked']=[copy.deepcopy(geometry['hull'])]
    if blocked_kind=='out_of_bounds': item=box(dimensions=(2.,2.,.2))
    assert placements(core,geometry,item)['placements']==[]


def test_m3_coplanar_union_does_not_invent_support_across_gap(core):
    geometry=scene();floor=geometry['supports'][0]
    geometry['supports']=[dict(floor,lower=[0.,0.,.53],upper=[.2,1.,.53]),
                          dict(floor,lower=[.25,0.,.53],upper=[.45,1.,.53])]
    assert placements(core,geometry)['placements']==[]


def test_m8_lookahead_can_select_non_fifo_without_mutating_input(core):
    geometry=scene();items=[box('small',(.2,.2,.2)),box('large',(.7,.8,.5))]
    request=dict(operation='select',scene=geometry,boxes=items)
    original=copy.deepcopy(request)
    first=core.call(request)
    second=core.call(request)
    assert first['selections']==second['selections']
    assert first['selections']
    # In a one-placement fixture, true fitted volume strictly favors the later item.
    geometry['hull']['upper']=[.8,.8,1.03]
    geometry['supports'][0]['upper']=[.8,.8,.53]
    result=core.call(dict(operation='select',scene=geometry,boxes=items))
    assert result['selections'][0]['placement']['box_id']=='large'
    assert request['boxes']==original['boxes']


@pytest.mark.parametrize('items', [[box(str(i)) for i in range(6)],[box('same'),box('same')]])
def test_m8_buffer_count_and_duplicate_refusal(core,items):
    assert core.call(dict(operation='select',scene=scene(),boxes=items))['status']=='INPUT_INVALID'


def five_box_scene():
    geometry = scene()
    geometry['hull'] = dict(lower=[-.745, -.985, .53], upper=[.745, .985, 2.01])
    geometry['hull_margin_m'] = .02
    geometry['supports'] = [
        dict(lower=[-.745, -.985, z], upper=[.745, .985, z],
             z_container=z, observed=True, authority='observed')
        for z in [.53] + [1.9 + i * .01 for i in range(10)]
    ]
    return geometry


@pytest.mark.parametrize('dimensions', [(.42, .68, .27), (.37, .58, .24)])
def test_d01_equal_top_area_prefers_deeper_center(core, dimensions):
    request = dict(operation='select', scene=five_box_scene(), boxes=[box(dimensions=dimensions)])
    rows = core.call(request)['selections']
    # The old shallow edge made the longer X footprint overlap less entrance.
    # Against the back wall the shorter X footprint puts its center deeper.
    assert [s['placement']['directed_yaw_deg'] for s in rows] == [180, 0, 90, 270]
    assert [s['placement']['container_from_box']['translation'][0] for s in rows] == pytest.approx(
        [.725 - dimensions[i] / 2 for i in (0, 0, 1, 1)])
    assert all(s['predicted_volume_m3'] == pytest.approx(math.prod(dimensions)) for s in rows)
    assert core.call(request)['selections'] == rows


def buffered_boxes():
    return [box(str(i), dimensions) for i, dimensions in enumerate([
        (.45, .73, .30), (.42, .68, .27), (.40, .63, .25),
        (.45, .73, .30), (.37, .58, .24)])]


def test_d02_each_depth_preserves_first_box_representatives(core):
    items = buffered_boxes()
    for order in [items, list(reversed(items))]:
        rows = core.call(dict(operation='select', scene=five_box_scene(), boxes=order))['selections']
        assert len(rows) == 8
        assert all(r['predicted_count'] == 3 for r in rows)
        assert {r['placement']['box_id'] for r in rows} == {item['id'] for item in items}
        assert [round(r['predicted_volume_m3'], 7) for r in rows] == sorted(
            (round(r['predicted_volume_m3'], 7) for r in rows), reverse=True)


def test_d03_spare_slots_preserve_distinct_footprints(core):
    request = dict(operation='select', scene=five_box_scene(), boxes=buffered_boxes())
    rows = core.call(request)['selections']
    footprint = {(r['placement']['box_id'], r['placement']['directed_yaw_deg'] % 180) for r in rows}
    assert len(footprint) == 8
    assert rows == core.call(request)['selections']
    single = core.call(dict(request, boxes=request['boxes'][:1]))['selections']
    assert {r['placement']['directed_yaw_deg'] for r in single} == {0, 90, 180, 270}


def test_coplanar_union_and_blocked_layer_at_release(core):
    g = scene()
    g['supports'] = [
        dict(lower=[0., 0., .53], upper=[.2, .3, .53], z_container=.53,
             observed=True, authority='left'),
        dict(lower=[.2, 0., .53], upper=[.4, .3, .53], z_container=.53,
             observed=True, authority='right'),
        dict(lower=[0., 0., .95], upper=[.1, .1, .95], z_container=.95,
             observed=True, authority='small')]
    g['blocked'] = [dict(lower=[0., 0., .79], upper=[1., 1., .95])]
    candidates = placements(core, g)['placements']
    assert candidates and all(p['support_authority'] == 'left;right;' for p in candidates)
    g['blocked'][0]['lower'][2] = .779
    assert placements(core, g)['placements'] == []
    g['blocked'][0] = dict(lower=[0., 0., .53], upper=[1., 1., .531])
    assert placements(core, g)['placements'] == []
    g['blocked'] = []
    g['supports'][1]['lower'][0] += .001
    assert placements(core, g)['placements'] == []


def test_lookahead_preserves_room_for_padded_release_between_cargo(core):
    geometry = scene()
    geometry['hull']['upper'] = [1., .5, .86]
    geometry['hull_margin_m'] = .02
    geometry['supports'][0]['upper'] = [1., .5, .53]
    geometry['placed'] = [dict(id='fixed', lower=[0., 0., .53], upper=[.14, .5, .73])]
    items = [box('wide', (.42, .46, .2)), box('small', (.38, .46, .2))]
    for item in items:
        x, y, z = item['dimensions_wdh']
        for contact in item['contacts']:
            contact['collision_dimensions_wdh'] = [x + .02, y + .02, z]
            contact['tool_from_collision_box'] = pose(-contact['offset_box_m'][0], 0., -.17)
    request = dict(operation='select', scene=geometry, boxes=items)
    rows = core.call(request)['selections']
    assert rows and rows[0]['predicted_count'] == 2
    assert rows[0]['placement']['directed_yaw_deg'] % 180 == 0
    geometry['blocked'] = [dict(lower=[.62, 0., .74], upper=[.65, .5, .78])]
    assert core.call(request)['selections'][0]['predicted_count'] == 1
