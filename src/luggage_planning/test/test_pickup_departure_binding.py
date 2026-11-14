"""Whole-operation support admission cannot fall back to generic exemptions."""
import copy

import pytest
from luggage_msgs.msg import RouteContact, RouteLegResultV2, RouteLegV2
from moveit_msgs.msg import PlanningScene

from luggage_planning.joint_operation.pickup_departure import (
    bind_departure_leg, scoped_support_response,
)
from luggage_planning.motion.planning_scene_client import build_collision_object_v2
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from luggage_planning.placement_prior.contracts import Transform


def binding():
    scene=PlanningScene()
    scene.world.collision_objects=[build_collision_object_v2('pickup_platform',
        (0.,0.,-.5),(0.,0.,0.,1.),(2.,2.,1.))]
    geometry=freeze_geometry((.4,.4,.2),(0.,0.,.1),(0.,0.,0.,1.),
        EnvelopeLimits(0.,(.1,.1,.1),(.01,.01),.01))
    start=Transform((0.,0.,.2),(1.,0.,0.,0.))
    finish=Transform((0.,0.,.5),(1.,0.,0.,0.))
    leg=RouteLegV2(edge_id='pick_lift',carrying=True,n_samples=3)
    bind_departure_leg(leg,scene,geometry,start,finish,'pickup_box')
    contact=RouteContact(body_1='pickup_box',body_2='pickup_platform',sample_index=0,depth=.01)
    return scene,geometry,leg,RouteLegResultV2(support_contacts=[contact])


def test_typed_binding_retains_nominal_size_and_tool_relation():
    _,geometry,leg,result=binding()
    assert scoped_support_response(result,leg)
    assert tuple(leg.pickup_departure.nominal_dimensions_wdh)==geometry.measured_dimensions_wdh
    assert tuple(leg.pickup_departure.nominal_dimensions_wdh)!=geometry.conservative.dimensions_wdh
    assert leg.pickup_departure.tool_from_nominal_box.position.z==.1
    assert leg.support_payload_id=='pickup_box'


@pytest.mark.parametrize('damage',[
    'disabled','phase','unloaded','pair','other_contact','outside_sample','negative_depth','nan_depth',
])
def test_changed_support_evidence_cannot_authorize_whole_operation(damage):
    _,_,leg,result=binding()
    if damage=='disabled':leg.pickup_departure.support_object_id=''
    elif damage=='phase':leg.edge_id='carry'
    elif damage=='unloaded':leg.carrying=False
    elif damage=='pair':leg.support_object_id='other'
    elif damage=='other_contact':result.support_contacts[0].body_1='suction_panel'
    elif damage=='outside_sample':result.support_contacts[0].sample_index=3
    elif damage=='negative_depth':result.support_contacts[0].depth=-.001
    else:result.support_contacts[0].depth=float('nan')
    assert not scoped_support_response(result,leg)


def test_generic_support_pair_is_not_a_whole_operation_certificate():
    leg=RouteLegV2(edge_id='pick_lift',carrying=True,support_payload_id='pickup_box',
        support_object_id='pickup_platform')
    assert not scoped_support_response(RouteLegResultV2(),leg)


def test_platform_disabled_has_no_contact_permission_and_other_legs_remain_strict():
    scene,geometry,_,_=binding()
    scene.world.collision_objects=[]
    start=Transform((0.,0.,.2),(1.,0.,0.,0.));finish=Transform((0.,0.,.5),(1.,0.,0.,0.))
    for name in ('pick_lift','carry','place_release','place_retreat'):
        leg=RouteLegV2(edge_id=name,carrying=True)
        bind_departure_leg(leg,scene,geometry,start,finish,'pickup_box')
        assert not leg.support_payload_id and not leg.support_object_id
        assert scoped_support_response(RouteLegResultV2(),leg)


def test_duplicate_support_is_not_resolved_by_first_match():
    scene,geometry,_,_=binding()
    scene.world.collision_objects.append(copy.deepcopy(scene.world.collision_objects[0]))
    with pytest.raises(ValueError,match='PICKUP_SUPPORT_DUPLICATE'):
        bind_departure_leg(RouteLegV2(edge_id='pick_lift'),scene,geometry,
            Transform((0.,0.,.2),(1.,0.,0.,0.)),Transform((0.,0.,.5),(1.,0.,0.,0.)),'pickup_box')
