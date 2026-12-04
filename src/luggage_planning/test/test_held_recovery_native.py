"""Real native held return and exact ROS dispatch; synthetic controller only."""
from dataclasses import asdict,replace
import hashlib
import json
import os
import time

import pytest
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message,deserialize_message

from luggage_planning.joint_operation.planner import JointOperationPlanner
from luggage_planning.joint_operation.phase_endpoints import NativeOperationPhasePort
from luggage_planning.joint_operation.single_path_certification import NativeSinglePathCertificationPort
from luggage_planning.joint_operation.recovery_planner import HeldReturnPlanner
from luggage_planning.joint_operation.recovery_motion import execute_return_leg
from luggage_planning.joint_operation.scenes import _box
from luggage_planning.placement_prior.contracts import Transform
from test_joint_operation_endpoints_native import native_stack,candidate_for
from test_joint_operation_motion_native import controller

pytestmark=pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_ENDPOINT_EXECUTABLE'),
    reason='explicit installed native recovery gate')


@pytest.fixture(scope='module')
def native_gate(native_stack):
    # Reuse the synthetic ROS controller with the actual endpoint model.
    return native_stack


@pytest.fixture(scope='module')
def returned(native_stack):
    stack=native_stack
    identity,start,candidate,_=candidate_for(stack.model,return_snapshot=True)
    original=JointOperationPlanner(stack.endpoints,stack.connections,stack.certifier,
        velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=2.5,max_branch_attempts=4).prepare(
            identity,start,(candidate,),budget_s=20.)
    assert original.status=='PLAN_READY',original.trace
    failed=original.plan
    scene=deserialize_message(candidate.scenes.carry.scene_cdr,PlanningScene)
    xyz=candidate.world_from_pick_box.translation
    h=candidate.predicted_attachment.measured_dimensions_wdh[2]
    scene.world.collision_objects.append(_box('pickup_platform',(.4,.35,.03),
        Transform((xyz[0],xyz[1],xyz[2]-h/2-.015),(0.,0.,0.,1.)),'world'))
    raw=serialize_message(scene)
    snapshot=replace(candidate.scenes.carry,scene_cdr=raw,scene_content_hash=hashlib.sha256(raw).hexdigest())
    phase=NativeOperationPhasePort(stack.node,max_query_s=3.,
        recorder=lambda kind,raw:stack.record('return_phase',kind,raw))
    assert phase.client.wait_for_service(timeout_sec=5.)
    certifier=NativeSinglePathCertificationPort(stack.node,stack.model,velocity_limits=(.314,)*6,
        acceleration_limits=(.314,)*6,max_samples=50000,
        recorder=lambda kind,raw:stack.record('return_certification',kind,raw))
    planner=HeldReturnPlanner(stack.model,phase,stack.connections,certifier,
        velocity_scale=.2,acceleration_scale=.1)
    start=next(leg for leg in failed.legs if leg.name=='pick_lift').knots[-1].positions
    events=[]
    plan=planner.prepare(failed,snapshot,candidate.predicted_attachment,start,
        request_id='native-held-return',robot_state_stamp_ns=20,
        pickup_object_id=candidate.scenes.pickup_object_id,deadline=time.monotonic()+120.,
        cancelled=lambda:False,source_current=lambda *args:True,
        record=lambda name,value:events.append(dict(name=name,value=value)))
    (stack.directory/'held_return_plan.json').write_text(json.dumps(dict(
        scope='native planning and synthetic controller; physical release not evaluated',
        failed_plan_digest=failed.plan_digest,route_digest=plan.route_digest,
        legs=[asdict(leg) for leg in plan.legs],certificates=plan.certificate_ids,
        target=asdict(plan.target),events=events),indent=2))
    return plan,certifier


@pytest.mark.parametrize('damage',(None,'path','scene','deadline','source'))
def test_held_return_exact_native_dispatch_preserves_owner_and_refuses_changed_inputs(
        native_stack,returned,controller,damage):
    plan,certifier=returned
    c=controller;c.state.mode='success';c.state.accept_gate.set();c.state.execution_gate.set()
    before=len(c.state.goals);dispatched=[]
    # The first carry is enough for refusal controls. The positive control
    # independently checks and dispatches all three unchanged return legs.
    for index in range(3 if damage is None else 1):
        c.update(plan.legs[index].knots[0].positions)
        def validate(actual,actual_index):
            snapshot=actual.scene_for(actual_index)
            request,response=certifier.validate(snapshot,actual.legs[actual_index],actual.route_digest,
                deadline=actual.deadline,cancelled=lambda:False)
            if damage=='path':request.legs[0].knots.points[-1].positions[0]+=.1
            if damage=='scene':request.load_state_scenes[0].robot_state.attached_collision_objects=[]
            return snapshot,request,response
        result=execute_return_leg(c.port,plan,index,validate_current=validate,
            source_current=lambda:damage!='source',read_joints=c.sample,
            deadline=plan.deadline+(1. if damage=='deadline' else 0.),
            cancelled=lambda:False,on_dispatch=dispatched.append)
        c.record('held_return_outcome',json.dumps(dict(damage=damage,index=index,outcome=asdict(result))).encode())
        assert result.success==(damage is None),result
        assert result.terminal and not c.arbiter.locked()
    assert len(c.state.goals)-before==(3 if damage is None else 0)
    assert dispatched==([0,1,2] if damage is None else [])
