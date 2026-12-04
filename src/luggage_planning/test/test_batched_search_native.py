"""Installed first-certificate batch control using the unchanged native chain."""
from dataclasses import replace
import json
import os
import time

import pytest
from luggage_planning.joint_operation.phase_endpoints import NativeOperationPhasePort
from luggage_planning.joint_operation.search_types import SearchContext
from luggage_planning.joint_operation.batched_planner import BatchedSearchPlanner
from test_joint_operation_endpoints_native import native_stack, candidate_for

pytestmark=pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_ENDPOINT_EXECUTABLE'),
                             reason='explicit installed batch native control')


def test_first_ranked_batch_candidate_is_completely_certified(native_stack):
    stack=native_stack
    identity,start,first,snapshot=candidate_for(stack.model,return_snapshot=True)
    second=replace(first,candidate_id='alias-of-first')
    phases=NativeOperationPhasePort(stack.node,max_query_s=3.,
        recorder=lambda kind,raw:stack.record('phase',kind,raw))
    assert phases.client.wait_for_service(timeout_sec=5.)
    deadline=time.monotonic()+25.
    context=SearchContext(identity,snapshot,start,'fixture-tool',('wdh',),'batch-native-control',deadline)
    planner=BatchedSearchPlanner(stack.endpoints,stack.connections,stack.certifier,
        phase_port=phases,velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=2.5,
        max_branch_attempts=8,max_branch_attempts_per_candidate=4)
    result=planner.prepare(identity,start,(first,second),search_context=context,budget_s=25.,
        absolute_deadline=deadline,solution_score=lambda candidate:(0,))
    (stack.directory/'batch-native-result.json').write_text(json.dumps(dict(status=result.status,
        trace=result.trace,elapsed_s=result.elapsed_s),indent=2))
    assert result.status=='PLAN_READY',result.trace
    assert len(result.plan.legs)==6 and result.plan.candidate_id==first.candidate_id
    assert len([row for row in stack.records if row['port']=='certification' and row['kind']=='request'])==1
    assert not any(row[0]=='improvement_started' for row in result.trace)

    # Exercise the actual runtime callback with this independently certified
    # incumbent, not only a hand-built ValidateRouteV2 request.
    from pathlib import Path
    from ament_index_python.packages import get_package_prefix
    from luggage_planning.trajectory_postprocess.native_worker import NativePostprocessWorker
    from luggage_planning.trajectory_postprocess.operation import CarryPostprocessor
    scratch=stack.directory/'postprocess';scratch.mkdir()
    worker=NativePostprocessWorker(Path(get_package_prefix('luggage_planning'))/'lib/luggage_planning/trajectory_postprocess_worker',
        scratch_directory=scratch,recorder=lambda name,raw:stack.record('postprocess',name,raw))
    # A separately recertified slow baseline makes positive adoption observable;
    # keep geometry, raw winding and every other operation leg identical.
    from luggage_planning.joint_operation.contracts import seal_operation_plan
    from luggage_planning.joint_operation.planner import certificate_matches
    slow_leg=replace(result.plan.legs[3],knots=tuple(
        replace(k,time_from_start_ns=4*k.time_from_start_ns,
            velocities=tuple(v/4 for v in k.velocities),
            accelerations=tuple(a/16 for a in k.accelerations)) for k in result.plan.legs[3].knots))
    slow=seal_operation_plan(replace(result.plan,legs=(*result.plan.legs[:3],slow_leg,*result.plan.legs[4:]),
        certificate_id='pending-native-certification',plan_digest=''))
    receipt=stack.certifier.certify(slow,result.candidate,deadline=deadline,cancelled=lambda:False)
    assert certificate_matches(receipt,slow,result.candidate)
    slow=seal_operation_plan(replace(slow,certificate_id=receipt.certificate_id,plan_digest=''))
    trace=[]
    optimizer=CarryPostprocessor(worker,stack.robot_description,stack.robot_description_semantic,stack.certifier)
    improved=optimizer.improve(slow,result.candidate,result.carry_constraint_spans,
        deadline=deadline,cancelled=lambda:False,current=lambda limit:True,trace=trace)
    (stack.directory/'runtime-postprocess-result.json').write_text(json.dumps(dict(trace=trace,
        original_duration_s=slow.legs[3].knots[-1].time_from_start_ns/1e9,
        selected_duration_s=improved.legs[3].knots[-1].time_from_start_ns/1e9 if improved else None),indent=2))
    assert improved is not None
    assert trace[-1][2]=='CERTIFIED_NET_IMPROVEMENT',trace
    assert improved.certificate_id!=slow.certificate_id
    assert all(improved.legs[i]==result.plan.legs[i] for i in (0,1,2,4,5))
    assert improved.world_from_settled_box==result.plan.world_from_settled_box
