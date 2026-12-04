"""Actual PICK/align sharing across two distinct placements, fully certified."""
from dataclasses import replace
import json
import os
import time

import pytest
from luggage_planning.joint_operation.phase_endpoints import NativeOperationPhasePort
from luggage_planning.joint_operation.scenes import build_operation_scenes
from luggage_planning.joint_operation.search_types import SearchContext
from luggage_planning.joint_operation.joint_planner import JointSearchPlanner
from test_joint_operation_endpoints_native import native_stack, candidate_for

pytestmark = pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_ENDPOINT_EXECUTABLE'),
                               reason='explicit installed shared-native gate')


def test_joint_native_two_regions_share_witnesses_and_keep_full_certificates(native_stack):
    stack = native_stack
    identity, start, first, snapshot = candidate_for(stack.model, return_snapshot=True)
    _, _, second = candidate_for(stack.model, place_q=(.02, -.4, 1., 0., -.6, 3.141592653589793))
    second = replace(second, candidate_id='second-placement', scenes=build_operation_scenes(snapshot,
        pickup_object_id=first.scenes.pickup_object_id, geometry=second.predicted_attachment,
        world_from_pick_box=second.world_from_pick_box, world_from_settled_box=second.world_from_settled_box))
    assert first.world_from_settled_box != second.world_from_settled_box
    phase_port = NativeOperationPhasePort(stack.node, max_query_s=3.,
        recorder=lambda kind, raw: stack.record('phase', kind, raw))
    assert phase_port.client.wait_for_service(timeout_sec=5.)
    deadline = time.monotonic()+20.
    context = SearchContext(identity, snapshot, start, 'fixture-tool', ('wdh',), 'native-joint-control', deadline)
    planner = JointSearchPlanner(stack.endpoints, stack.connections, stack.certifier,
        phase_port=phase_port, velocity_scale=.2, acceleration_scale=.1,
        certification_reserve_s=2.5, max_branch_attempts=8, max_branch_attempts_per_candidate=4)
    result = planner.prepare(identity, start, (first, second), search_context=context,
        budget_s=20., absolute_deadline=deadline, group_for=lambda value:(False,value.candidate_id,0,'wdh'),
        solution_score=lambda value: (value.candidate_id != second.candidate_id,))
    assert result.status == 'PLAN_READY', result.trace
    assert result.plan.candidate_id == second.candidate_id
    assert sum(len(row) >= 2 and row[1] == 'PLAN_READY' for row in result.trace) == 2
    session = next(row[1] for row in result.trace if row[0] == 'search_session')
    assert session['counts']['local_pick_calls'] == 1
    assert session['counts']['local_place_calls'] == 2
    assert session['counts']['connection_calls'] == 3
    assert session['counts']['valid_hits'] == 2 and session['saved_calls'] == 2
    assert sum(row['port'] == 'phase' and row['kind'] == 'local_phase_request' for row in stack.records) == 3
    assert sum(row['port'] == 'connection' and row['kind'] == 'request' for row in stack.records) == 3
    assert sum(row['port'] == 'certification' and row['kind'] == 'request' for row in stack.records) == 2
    (stack.directory/'joint-sharing-certified.json').write_text(json.dumps(dict(
        session=session, plan_digest=result.plan.plan_digest, certificate_id=result.plan.certificate_id,
        candidate_id=result.plan.candidate_id, elapsed_s=result.elapsed_s, trace=result.trace), indent=2))
