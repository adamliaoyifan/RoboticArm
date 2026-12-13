"""Scene overlays affect bounded search, while native gates retain authority."""
import copy
import math
from types import SimpleNamespace

import pytest
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene, CollisionObject
from rclpy.serialization import serialize_message
from shape_msgs.msg import SolidPrimitive

from luggage_planning.placement_prior.clearance_geometry import scene_box_bounds
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.ranking import rank_payload_clearance


def box(identity, frame='world'):
    obj=CollisionObject(id=identity)
    obj.header.frame_id=frame
    obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.4,.2,.2])]
    p=Pose();p.orientation.w=1.;p.position.x=1.
    obj.primitive_poses=[p]
    return obj


def test_scene_projection_composes_object_shape_and_container_poses_without_mutation():
    scene=PlanningScene()
    placed=box('previous-cargo')
    placed.pose.position.y=2.
    placed.pose.orientation.z=math.sin(math.pi/4)
    placed.pose.orientation.w=math.cos(math.pi/4)
    scene.world.collision_objects=[placed,box('pickup'),box('placement-prior-occ-voxel-0')]
    raw=serialize_message(scene)
    before=copy.deepcopy(scene)
    snapshot=SimpleNamespace(scene_cdr=raw,
        world_from_container=Transform((0.,1.,0.),(0.,0.,0.,1.)))
    bounds=scene_box_bounds(snapshot,pickup_object_id='pickup')
    assert len(bounds)==1
    assert bounds[0][0]==pytest.approx((-.1,1.8,-.1))
    assert bounds[0][1]==pytest.approx((.1,2.2,.1))
    assert scene==before and snapshot.scene_cdr==raw


def test_native_container_boxes_and_legacy_object_pose_are_supported():
    scene=PlanningScene();scene.world.collision_objects=[box('cargo','container_link')]
    snapshot=SimpleNamespace(scene_cdr=serialize_message(scene),
        world_from_container=Transform((9.,9.,9.),(0.,0.,0.,1.)))
    low,high=scene_box_bounds(snapshot,pickup_object_id='pickup')[0]
    assert low==pytest.approx((.8,-.1,-.1))
    assert high==pytest.approx((1.2,.1,.1))


def test_scene_overlay_marks_nominally_free_fallback_without_veto_or_extra_padding():
    volume=SimpleNamespace(dimensions_xyz=[10]*3,states=bytes([1])*1000,
        active=[True]*1000,origin_container=[0.]*3,resolution_m=.1)
    blocked=dict(center_container=[.5,.5,.5],heading_theta=0.,candidate_id='blocked',
        support_layer_z=0.,depth_m=.5)
    clear=dict(blocked,center_container=[.2,.5,.5],candidate_id='clear',depth_m=.2)
    rows=[blocked,clear];bounds=(((.45,.45,.45),(.55,.55,.55)),);hints={}
    result=rank_payload_clearance(rows,[.1]*3,volume,.02,scene_bounds=bounds,
        on_hint=lambda i,o,b:hints.update({i:(o,b)}))
    assert result==[clear,blocked] and hints['blocked']==(False,True)
    assert rank_payload_clearance(rows,[.1]*3,volume,.02,scene_bounds=bounds,
        preserve_packing_order=True)==rows
    # The overlay itself is not padded: a 1cm gap remains clear even with
    # a larger O-only padding and entirely known-free O.
    near=dict(clear,center_container=[.39,.5,.5],candidate_id='near')
    rank_payload_clearance([near],[.1]*3,volume,.1,scene_bounds=bounds,
        on_hint=lambda i,o,b:hints.update({i:(o,b)}))
    assert hints['near']==(False,False)


def test_production_slot_provider_uses_frozen_scene_when_reserving_fallbacks():
    from test_placement_prior_requests import confirmed_grid, confirmed_volume
    from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
    from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
    scene=PlanningScene();cargo=box('previous-cargo','container_link')
    cargo.primitives[0].dimensions=[.2,.2,.2]
    cargo.primitive_poses[0].position.x=0.
    cargo.primitive_poses[0].position.z=.35
    scene.world.collision_objects=[cargo]
    snapshot=SimpleNamespace(scene_cdr=serialize_message(scene),
        world_from_container=Transform((0.,0.,0.),(0.,0.,0.,1.)))
    owner=SimpleNamespace(limits=EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.),
        margin=0.,vertical_margin=0.,slot_limit=256,pickup_id='pickup')
    request=SimpleNamespace(detection=SimpleNamespace(width=.2,depth=.2,height=.2),
        placement_task_mode='',slots=[],candidate_limit=8)
    provider=JointOperationPrepareNode._placements
    old=provider(owner,request,confirmed_grid(),confirmed_volume())
    current=provider(owner,request,confirmed_grid(),confirmed_volume(),ranking_snapshot=snapshot)
    def nearest(rows):
        return min(sum(v*v for v in r.container_from_box.translation[:2]) for r in rows)
    # Scene hints reorder the preferred slots without vetoing any proposal.
    assert {p.slot_id for p in old} == {p.slot_id for p in current}
    assert len(old) == len(current) > request.candidate_limit
    assert nearest(current[:request.candidate_limit]) > nearest(old[:request.candidate_limit])
    assert all(r.container_from_box.translation[2]==pytest.approx(.35) for r in current)
