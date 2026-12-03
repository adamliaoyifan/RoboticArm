"""Opt-in priority mode with actual native IK/connection/certification, no motion."""
import os,time,json
import pytest
from luggage_planning.joint_operation.phase_endpoints import NativeOperationPhasePort
from luggage_planning.joint_operation.search_types import SearchContext
from luggage_planning.joint_operation.batched_planner import BatchedSearchPlanner
from test_joint_operation_endpoints_native import native_stack,candidate_for
pytestmark=pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_ENDPOINT_EXECUTABLE'),reason='explicit native gate')


def test_priority_delivers_full_certificate_and_retains_original_safety(native_stack):
    stack=native_stack
    identity,start,candidate,snapshot=candidate_for(stack.model,return_snapshot=True)
    phase=NativeOperationPhasePort(stack.node,max_query_s=3.,recorder=lambda k,r:stack.record('phase',k,r))
    assert phase.client.wait_for_service(timeout_sec=5.)
    deadline=time.monotonic()+25.
    context=SearchContext(identity,snapshot,start,'fixture-tool',('wdh',),'priority-native-control',deadline)
    planner=BatchedSearchPlanner(stack.endpoints,stack.connections,stack.certifier,phase_port=phase,
        velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=2.5,
        max_branch_attempts=8,max_branch_attempts_per_candidate=4)
    planner.placement_policy='priority'
    result=planner.prepare(identity,start,(candidate,),search_context=context,budget_s=25.,
        absolute_deadline=deadline,solution_score=lambda c:(0,))
    (stack.directory/'priority-result.json').write_text(json.dumps(dict(status=result.status,trace=result.trace,
        elapsed_s=result.elapsed_s),indent=2))
    assert result.status=='PLAN_READY',result.trace
    assert len(result.plan.legs)==6
    assert any(r[0]=='improvement_window' for r in result.trace)
    assert not any(r[0]=='first_certificate_return' for r in result.trace)
