"""Behavioural read-only adapters; injected ports expose every boundary call."""
from dataclasses import replace
import threading
import time
from types import SimpleNamespace as NS

import pytest
from sensor_msgs.msg import JointState
from luggage_msgs.srv import ProbeMotionSegmentV2
from luggage_mapping.source import same_planning_source_identity, map_source_to_message
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.endpoints import endpoint_evidence
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.standalone.context import ReadOnlyPlanningContext
from luggage_planning.standalone.probe import IndependentProbeService
from luggage_planning.standalone.select import admit_select_inputs
from test_preparation_refresh import source
from test_placement_prior_requests import confirmed_grid, confirmed_volume
from test_joint_operation_endpoints import fixture, query, response
from test_joint_operation_scenes import baseline
from test_isolated_pick_phases import geometry
from test_select_place_path_service import _legs
from luggage_planning.adapters.trajectory_records import _route_motion_messages


def test_repeated_observation_preserves_content_identity_and_original_age():
    original = source(3)
    later = replace(original, observed_revision=99, last_integrated_stamp_ns=99*10**9)
    assert same_planning_source_identity(original, later)
    assert original.last_integrated_stamp_ns == 3*10**9
    for changes in ({'map_revision':4}, {'epoch':'4'}, {'validity_generation':5},
                    {'content_sha256':'f'*64}, {'geometry_hash':'other'}):
        assert not same_planning_source_identity(original, replace(later, **changes))


def test_map_mismatch_refuses_before_scene_read_or_native_work():
    calls = []
    context = object.__new__(ReadOnlyPlanningContext)
    context.param = lambda name,default:default
    context.validity = object()
    context.rpc = NS(call=lambda *args:calls.append(args[-1]) or NS(epoch='3'))
    context.map = NS(capture=lambda **kwargs:NS(source=source(3)))
    with pytest.raises(ValueError, match='INDEPENDENT_MAP_SOURCE_MISMATCH'):
        context.capture(request_id='probe',scene_revision='scene',deadline=time.monotonic()+1.,
            expected_source=source(4))
    assert calls == ['standalone_validity']


def test_place_only_view_does_not_require_unused_pick_branch_but_validates_place_identity():
    _, candidate = fixture()
    request = query(candidate)
    reply = response(request)
    reply.pick_branches = []
    reply.reason = 'NO_PICK_LOCAL_BRANCH'
    assert not endpoint_evidence(reply,request,candidate).complete
    view = endpoint_evidence(reply,request,candidate,place_only=True)
    assert view.complete and len(view.place_branches)==1 and not view.pick_branches
    reply.snapshot_id = 'wrong'
    assert not endpoint_evidence(reply,request,candidate,place_only=True).complete


def probe_fixture():
    calls = []
    snap = baseline()
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message
    scene = deserialize_message(snap.scene_cdr,PlanningScene)
    scene.robot_state.joint_state = JointState(name=list(OPERATION_JOINTS),position=[0.]*6)
    captured = NS(source=source(3),surface=confirmed_grid(),volume=confirmed_volume())
    service = object.__new__(IndependentProbeService)
    service.context = NS(capture=lambda **kwargs:(captured,scene,snap,None),
        recheck=lambda *args:calls.append('recheck'))
    service.planner = NS(certifier=NS(certify=lambda *args,**kwargs:
        calls.append(('certify',args)) or NS(accepted=True,certificate_id='native-cert')))
    service.lock = threading.Lock()
    service.record = lambda *args:None
    request = ProbeMotionSegmentV2.Request(budget_s=5.)
    request.segment = _route_motion_messages(_legs(1),dict(request_id='req-1',scene_revision='scene-1'))[0]
    return service,request,calls,scene


def test_joint_probe_calls_full_timed_certification_and_rechecks_without_actuator_ports():
    service,request,calls,_ = probe_fixture()
    result = service.handle(request,ProbeMotionSegmentV2.Response())
    assert result.success and result.ik_ok and result.fraction==1.
    assert result.certificate_id=='native-cert' and result.map_source.bound
    assert calls[0][0]=='certify' and calls[1]=='recheck'
    assert not hasattr(service,'controller') and not hasattr(service,'vacuum')


def test_attached_probe_requires_actual_geometry_before_any_native_work():
    from moveit_msgs.msg import AttachedCollisionObject
    service,request,calls,scene = probe_fixture()
    scene.robot_state.attached_collision_objects = [AttachedCollisionObject()]
    result = service.handle(request,ProbeMotionSegmentV2.Response())
    assert not result.success and result.message=='ACTUAL_ATTACHMENT_GEOMETRY_REQUIRED'
    assert not calls


def test_select_redundant_grasp_cannot_override_owner_geometry():
    g = geometry()
    identity = Transform((0.,0.,0.),(0.,0.,0.,1.))
    captured = NS(surface=confirmed_grid(),source=source(3))
    current = captured.surface.record()
    captured.source = replace(captured.source,geometry_hash=current['geometry_hash'])
    grasp = Transform(g.t_tool_box_translation,g.t_tool_box_quaternion_xyzw).inverse()
    request = dict(surface=current,geometry_hash=captured.source.geometry_hash,map_revision=3,
        inner_size=(1.,1.,1.),container_transform=dict(translation=identity.translation,
        quaternion_xyzw=identity.quaternion_xyzw),box_wdh=g.measured_dimensions_wdh,
        grasp=dict(position=grasp.translation,quaternion_xyzw=grasp.quaternion_xyzw),
        start_joints=(0.,)*6,start_tcp=dict(position=identity.translation,quaternion_xyzw=identity.quaternion_xyzw))
    context = NS(container=identity,model=NS(matches=lambda *args:True))
    start,_ = admit_select_inputs(request,captured,context,g)
    assert start==(0.,)*6
    request['grasp']['position']=(.123,0.,0.)
    with pytest.raises(ValueError,match='SELECT_GRASP_GEOMETRY_MISMATCH'):
        admit_select_inputs(request,captured,context,g)


@pytest.mark.parametrize('refuse_retreat',[False,True])
def test_carried_place_certifies_each_scene_and_never_returns_partial_success(refuse_retreat):
    from luggage_planning.joint_operation.connection import GeometricConnection
    from luggage_planning.standalone.place_path import CarriedPlacementPlanner
    _,candidate=fixture()
    request=query(candidate)
    local=endpoint_evidence(response(request),request,candidate,place_only=True)
    start=(0.,)*6
    calls=[]
    def certify(snapshot,leg,*args,**kwargs):
        calls.append((snapshot,leg))
        accepted=not (refuse_retreat and leg.phase=='retreat')
        return NS(accepted=accepted,certificate_id='cert-'+leg.name if accepted else '',reason='test refusal')
    router=NS(connect=lambda candidate,start,goal,**kwargs:
        GeometricConnection(True,True,'checked',(start,tuple(goal)),2),
        has_leg_plane_witness=lambda *args:True)
    planner=CarriedPlacementPlanner(NS(matches=lambda *args:True),
        NS(solve_place=lambda *args,**kwargs:local),router,NS(certify=certify),
        velocity_scale=.2,acceleration_scale=.1)
    args=dict(request_id='select',stamp_ns=1000,deadline=time.monotonic()+5.,trace=[])
    if refuse_retreat:
        with pytest.raises(ValueError,match='NO_CERTIFIED_CARRIED_PLACEMENT'):
            planner.plan(candidate,start,**args)
    else:
        plan=planner.plan(candidate,start,**args)
        assert [leg.phase for leg in plan.legs]==['carry','carry','retreat']
        assert len(plan.certificate_ids)==3
    assert [snapshot for snapshot,leg in calls]==[
        candidate.scenes.carry,candidate.scenes.carry,candidate.scenes.retreat]


@pytest.mark.parametrize('box_id,generation',[('claimed-box',0),('',2)])
def test_select_refuses_unverifiable_instance_claim_before_snapshot(monkeypatch,box_id,generation):
    import luggage_planning.standalone.select as select_module
    from luggage_msgs.srv import SelectPlacePathV2
    service=object.__new__(select_module.IndependentSelectService)
    service.lock=threading.Lock()
    service.record=lambda *args:None
    service.context=NS(capture=lambda **kwargs:pytest.fail('identity claim reached map/native work'))
    monkeypatch.setattr(select_module,'request_dict',lambda message:
        dict(box_id=box_id,generation=generation))
    result=service.handle(SelectPlacePathV2.Request(budget_s=1.),SelectPlacePathV2.Response())
    assert not result.success and result.reason_code=='SELECT_ATTACHMENT_IDENTITY_UNAVAILABLE'
    assert not result.motion_segments and result.slot_index==-1
