"""Behavioural phase/attachment tests; no controller or packing effects."""
from copy import deepcopy
from dataclasses import replace
import importlib.util
from pathlib import Path
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest
from moveit_msgs.msg import AttachedCollisionObject,PlanningScene
from rclpy.serialization import deserialize_message,serialize_message

from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from luggage_planning.geometry.pose import MotionSegment,Pose,Point,Quaternion
from luggage_planning.isolated_pick.planner import PickPhasePlanner
from luggage_planning.isolated_pick.service import phase_scene
from luggage_planning.isolated_pick.attachment_scene import apply_confirmed_attachment
from luggage_planning.joint_operation.scenes import _box
from test_joint_operation_scenes import baseline


def geometry():
    return freeze_geometry((.4,.3,.2),(.02,0.,.1),(1.,0.,0.,0.),
        EnvelopeLimits(5.,(.1,.1,.1),(0.,0.),.005))


def snapshot():
    return baseline()


def test_loaded_phase_requires_exact_attached_envelope_and_preserves_other_obstacles():
    g=geometry();source=snapshot()
    body=_box('pickup_box',g.conservative.dimensions_wdh,Transform(
        g.conservative.t_tcp_box_translation,g.conservative.t_tcp_box_quaternion_xyzw),'suction_contact_frame')
    scene=deserialize_message(source.scene_cdr,PlanningScene)
    original=[o for o in scene.world.collision_objects if o.id!='pickup_box']
    scene.robot_state.attached_collision_objects=[AttachedCollisionObject(
        link_name='suction_contact_frame',object=body)]
    bound=replace(source,scene_cdr=serialize_message(scene))
    result=phase_scene(bound,geometry=g,world_box=Transform((.5,0,.4),(0,0,0,1)),loaded=True)
    final=deserialize_message(result.scene_cdr,PlanningScene)
    assert final.world.collision_objects==original
    assert tuple(final.robot_state.attached_collision_objects[0].object.primitives[0].dimensions)==g.conservative.dimensions_wdh
    scene.robot_state.attached_collision_objects[0].object.primitives[0].dimensions[0]+=.001
    with pytest.raises(ValueError,match='ACTUAL_ATTACHMENT_SCENE_MISMATCH'):
        phase_scene(replace(source,scene_cdr=serialize_message(scene)),geometry=g,
            world_box=Transform((.5,0,.4),(0,0,0,1)),loaded=True)
    with pytest.raises(ValueError,match='UNLOADED_PHASE_HAS_ATTACHMENT'):
        phase_scene(bound,geometry=g,world_box=Transform((.5,0,.4),(0,0,0,1)),loaded=False)


def test_unloaded_incoming_preserves_physical_resting_dimensions():
    g=geometry()
    result=phase_scene(snapshot(),geometry=g,world_box=Transform((.5,0,.4),(0,0,0,1)),loaded=False)
    scene=deserialize_message(result.scene_cdr,PlanningScene)
    body=next(o for o in scene.world.collision_objects if o.id=='pickup_box')
    assert tuple(body.primitives[0].dimensions)==g.measured_dimensions_wdh
    assert not scene.robot_state.attached_collision_objects


class FakeLinearModel:
    path=()
    urdf=None
    def __init__(self):self.urdf=self
    def tcp(self,q,path):
        matrix=np.eye(4);matrix[:3,3]=q[:3];return matrix
    def matches(self,q,target):
        return np.linalg.norm(np.asarray(q[:3])-target.translation)<1e-8


@pytest.mark.parametrize('phase',['incoming','retry','loaded'])
def test_cartesian_phase_is_timed_checked_and_never_sent_as_pose(phase):
    calls=[]
    def refine(source,target,seed,**kwargs):
        calls.append(('ik',kwargs))
        return NS(complete=True,success=True,reason='exact',joints=(*target.translation,0.,0.,0.))
    def check(source,rows,**kwargs):
        calls.append(('check',rows));return NS(complete=True,valid=True,reason='valid')
    def certify(source,leg,digest,**kwargs):
        calls.append(('certify',leg,kwargs));return NS(accepted=True,certificate_id='certificate')
    planner=PickPhasePlanner(FakeLinearModel(),NS(refine=refine),None,NS(check=check),
        NS(certify=certify),velocity_scale=.2,acceleration_scale=.1)
    segment=MotionSegment(name='retry_reverse' if phase=='retry' else 'approach',type='cartesian',
        target_pose=Pose(position=Point(.03,0.,0.),orientation=Quaternion(w=1.)))
    result=planner.plan(snapshot(),[segment],(0.,)*6,request_id='pick',stamp_ns=1,
        geometry_digest=geometry().digest(),loaded=phase=='loaded',deadline=time.monotonic()+2.)
    assert len(result.legs)==1 and result.certificate_ids==('certificate',)
    leg=result.legs[0]
    assert leg.phase==('carry' if phase=='loaded' else 'pick')
    assert leg.knots[0].positions==(0.,)*6
    assert leg.knots[-1].positions[:3]==pytest.approx((.03,0.,0.))
    assert leg.knots[-1].time_from_start_ns>0
    assert [c[0] for c in calls].count('check')==1
    assert [c[0] for c in calls].count('certify')==1


def test_refused_cartesian_never_produces_partial_plan():
    planner=PickPhasePlanner(FakeLinearModel(),NS(refine=lambda *a,**k:NS(
        complete=True,success=False,reason='collision')),None,None,None,
        velocity_scale=.2,acceleration_scale=.1)
    segment=MotionSegment(name='approach',type='cartesian',target_pose=Pose(
        position=Point(.03,0.,0.),orientation=Quaternion(w=1.)))
    with pytest.raises(ValueError,match='CARTESIAN_IK:collision'):
        planner.plan(snapshot(),[segment],(0.,)*6,request_id='pick',stamp_ns=1,
            geometry_digest='geometry',loaded=False,deadline=time.monotonic()+2.)


def test_confirmed_attachment_install_does_not_use_inert_legacy_attach_arguments():
    scene=deserialize_message(baseline().scene_cdr,PlanningScene)
    class FakeScene:
        def get_scene(self,*args):return deepcopy(scene)
        def apply_diff(self,diff):
            scene.world.collision_objects=[o for o in scene.world.collision_objects if o.id!='pickup_box']
            scene.robot_state.attached_collision_objects=deepcopy(diff.robot_state.attached_collision_objects)
            return True,'applied'
    ok,reason=apply_confirmed_attachment(FakeScene(),geometry())
    assert ok,reason
    body=scene.robot_state.attached_collision_objects[0].object
    assert tuple(body.primitives[0].dimensions)==geometry().conservative.dimensions_wdh
    assert body.primitive_poses[0].position.z==geometry().conservative.t_tcp_box_translation[2]


def hardware_ports():
    path=Path(__file__).parents[1]/'scripts/hardware_pick_driver.py'
    spec=importlib.util.spec_from_file_location('isolated_driver_under_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('loaded',[False,True])
def test_driver_generates_retry_and_loaded_exit_before_joint_execution(loaded):
    from luggage_msgs.msg import MotionSegmentV2
    module=hardware_ports();calls=[]
    leg=MotionSegmentV2(name='pick_retreat' if loaded else 'retry_reverse',segment_type='joint_path')
    def build(**kwargs):
        calls.append(('build',kwargs));return NS(success=True,motion_segments=[leg],certificate_ids=['cert'])
    def execute(message,*args,**kwargs):
        assert message.segment_type=='joint_path';calls.append(('execute',message));return True,'settled',None
    driver=NS(_typed=NS(build_pick_phase=build,plan_motion=execute),
        _measured_attachment=NS(geometry=geometry()) if loaded else None,_vacuum_state={'attached':loaded},
        _args=NS(plan_timeout=10.),_frame_scene_revision='scene',_frame_pick_msg=object(),
        _frame_request_id=lambda name:'request')
    ports=object.__new__(module.RosPickSessionPorts);ports._driver=driver
    segment=MotionSegment(name=leg.name,type='cartesian',target_pose=Pose(
        position=Point(.03,0.,0.),orientation=Quaternion(w=1.)))
    outcome=ports.execute_segment(segment,'candidate')
    assert outcome.ok,outcome.message
    assert [c[0] for c in calls]==['build','execute']
    assert calls[0][1]['suction_candidate_id']=='candidate'
    assert calls[0][1]['phase']==('attached_exit' if loaded else 'retry_reverse')
    assert calls[0][1]['geometry']==(geometry() if loaded else None)


def test_service_pick_keeps_selected_contact_and_omits_unloaded_departure():
    from luggage_planning.isolated_pick.service import IsolatedPickBuildService
    from luggage_msgs.srv import BuildMotionSequenceV2
    from test_typed_candidate_pick import request
    import threading
    owner=object.__new__(IsolatedPickBuildService)
    owner.lock=threading.Lock();owner.record=lambda *a:None
    owner.node=NS(has_parameter=lambda name:False)
    owner.clearances=lambda:None
    owner.limits=EnvelopeLimits(5.,(.1,.1,.1),(0.,0.),.005)
    captured=[]
    def plan(source,segments,start,**kwargs):
        captured.extend(segments)
        assert kwargs['loaded'] is False and kwargs['departure'] is None
        return 'plan'
    owner.planner=NS(plan=plan)
    scene=deserialize_message(snapshot().scene_cdr,PlanningScene)
    scene.robot_state.joint_state.name=['elfin_joint%d'%i for i in range(1,7)]
    scene.robot_state.joint_state.position=[0.]*6
    owner._capture=lambda *a:(None,scene,snapshot(),None)
    owner._finish=lambda req,resp,*a:setattr(resp,'success',True)
    response=owner.handle(request(),BuildMotionSequenceV2.Response())
    assert response.success,response.message
    assert [s.name for s in captured]==['pre_grasp','approach','attach']
    assert captured[-1].target_pose.position.x==pytest.approx(.532)


def test_loaded_certificate_binds_single_scene_index_and_existing_support_policy():
    from luggage_planning.joint_operation.single_path_certification import NativeSinglePathCertificationPort
    from luggage_planning.joint_operation.contracts import OperationLeg,JointKnot,OPERATION_JOINTS
    from luggage_msgs.srv import ValidateRouteV2
    from unittest.mock import patch
    source=snapshot();g=geometry();seen=[]
    leg=OperationLeg('pick_retreat','carry','request','scene',1,OPERATION_JOINTS,(
        JointKnot((0.,)*6,(0.,)*6,(0.,)*6,(),0),
        JointKnot((.001,)*6,(0.,)*6,(0.,)*6,(),100_000_000)))
    port=object.__new__(NativeSinglePathCertificationPort)
    port.model=NS(model_sha256=source.model_hash);port.max_samples=50000
    port.velocity_limits=port.acceleration_limits=(1.,)*6
    port.service=ValidateRouteV2;port.client=None
    port.rpc=NS(call=lambda client,request,*args:(seen.append(request) or object()))
    start=Transform((0.,0.,.5),(1.,0.,0.,0.));finish=Transform((0.,0.,.7),(1.,0.,0.,0.))
    with patch('luggage_planning.joint_operation.single_path_certification._valid_response',return_value=None):
        port.validate(source,leg,'route',deadline=time.monotonic()+1,cancelled=lambda:False,
            departure=(g,start,finish,'pickup_box'))
    assert seen[0].legs[0].load_state_index==0
    assert seen[0].legs[0].carrying
    assert seen[0].legs[0].edge_id=='pick_lift'
