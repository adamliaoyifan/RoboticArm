"""Request sharing controls: deterministic clock, real duplicate consumers."""
from copy import deepcopy
from dataclasses import replace
import hashlib
from types import SimpleNamespace

import pytest
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message, serialize_message

from luggage_planning.joint_operation.contracts import seal_operation_plan
from luggage_planning.joint_operation.phase_endpoints import build_phase_query
from luggage_planning.joint_operation.search_keys import input_key, attempt_key, phase_key, connection_key
from luggage_planning.joint_operation.search_session import SearchSession, WorkOutcome, retained_size
from luggage_planning.joint_operation.search_types import (
    SearchContext, ResultState, PlacementProposal, CertifiedIncumbent,
)
from luggage_planning.placement_prior.contracts import Transform
from test_joint_operation_planner import fixture, joints
from test_joint_operation_scenes import baseline, compose
from test_joint_operation_contracts import example_plan


def context_fixture():
    identity, candidate = fixture()
    snapshot = baseline()
    identity = replace(identity, model_sha256=snapshot.model_hash, geometry_hash=snapshot.geometry_hash,
        map_revision=snapshot.map_revision, scene_revision=snapshot.scene_revision,
        snapshot_id=hashlib.sha256(repr(snapshot.identity).encode()).hexdigest())
    candidate = replace(candidate, scenes=compose(snapshot))
    context = SearchContext(identity, snapshot, joints(0.), 'current-tool', ('wdh', 'dwh'), 'frozen-policy', 20.)
    clock = SimpleNamespace(now=1.)
    return context, candidate, clock


def session_fixture(**kwargs):
    context, candidate, clock = context_fixture()
    return SearchSession(context, clock=lambda: clock.now, **kwargs), candidate, clock


def execute(session, witness='check', attempt='attempt', *, consumer='one', payload=b'valid', state=ResultState.VALID):
    return session.run('local_pick', witness, attempt, consumer=consumer, producer_id='original-rpc',
        producer=lambda: WorkOutcome(state, payload, state is ResultState.VALID, reason='verified'))


def test_valid_and_running_consumers_reference_one_original_actual_call():
    session, _, _ = session_fixture()
    first = session.begin('local_pick', 'input', 'attempt', consumer='placement-a', producer_id='rpc-a')
    second = session.begin('local_pick', 'input', 'attempt', consumer='placement-b', producer_id='rpc-b')
    assert first.owner and not second.owner and first.future is second.future
    assert not first.future.done()
    calls = []
    def backend():
        calls.append('actual')
        return WorkOutcome(ResultState.VALID, ('complete paths',), False, reason='DEADLINE', source_refs=('rpc-a',))
    assert session.execute(second, backend) is first.future and not calls
    session.execute(first, backend)
    result = second.future.result()
    third = session.begin('local_pick', 'input', 'different-attempt', consumer='placement-c', producer_id='rpc-c')
    assert third.future.result() is result and result.producer_request_id == 'rpc-a'
    assert calls == ['actual'] and result.state is ResultState.VALID and not result.search_complete
    record = session.record()
    assert record['counts']['actual_calls'] == 1 and record['saved_calls'] == 2
    assert record['consumers'][result.result_id] == ['placement-a', 'placement-b', 'placement-c']


def test_timeout_scope_is_not_negative_validity_and_explicit_new_budget_or_seed_is_new_work():
    session, _, _ = session_fixture()
    witness = input_key('check', 'same inputs')
    old_attempt = attempt_key(witness, seeds=(0,), budget_s=2.)
    first = execute(session, witness, old_attempt, state=ResultState.INCOMPLETE)
    repeated = execute(session, witness, old_attempt, state=ResultState.INCOMPLETE)
    assert repeated is first and not session.valid
    for attempt in (attempt_key(witness, seeds=(1,), budget_s=2.),
                    attempt_key(witness, seeds=(0,), budget_s=2., allocation=1)):
        result = execute(session, witness, attempt, state=ResultState.INCOMPLETE)
        assert result.result_id != first.result_id
    assert session.counts['actual_calls'] == 3
    assert first.rejection_scope == () and first.state is ResultState.INCOMPLETE


def test_duplicate_while_backend_is_actually_running_joins_same_future():
    from concurrent.futures import ThreadPoolExecutor
    import threading
    session, _, _ = session_fixture()
    entered, release = threading.Event(), threading.Event()
    def backend():
        entered.set()
        assert release.wait(3.), 'test synchronization failed'
        return WorkOutcome(ResultState.VALID, b'one backend result', True)
    with ThreadPoolExecutor(max_workers=1) as pool:
        original = pool.submit(session.run, 'local_pick', 'key', 'attempt',
            consumer='first', producer_id='original-rpc', producer=backend)
        try:
            assert entered.wait(3.), 'backend did not start'
            duplicate = session.begin('local_pick', 'key', 'attempt', consumer='second', producer_id='not-submitted')
            assert not duplicate.owner and not duplicate.future.done()
        finally:
            release.set()
        assert original.result(3.) is duplicate.future.result(3.)
    assert session.counts['actual_calls'] == 1 and session.counts['inflight_hits'] == 1


def test_malformed_backend_outcome_finishes_consumers_without_negative_cache():
    session, _, _ = session_fixture()
    ticket = session.begin('admission', 'key', 'attempt', consumer='one', producer_id='producer')
    duplicate = session.begin('admission', 'key', 'attempt', consumer='two', producer_id='not-submitted')
    result = session.execute(ticket, lambda: WorkOutcome(ResultState.REJECTED)).result()
    assert duplicate.future.done() and duplicate.future.result() is result
    assert result.state is ResultState.INCOMPLETE and result.rejection_scope == ()
    assert session.counts['unclassified_backend_errors'] == 1


@pytest.mark.parametrize('change', ['phase', 'payload', 'acm', 'map', 'start', 'tool', 'validation'])
def test_changed_checker_input_has_zero_old_valid_hits(change):
    session, candidate, _ = session_fixture()
    query = build_phase_query(candidate, 'PICK', request_id='rpc', budget_s=2.)
    key = phase_key(session.context, query)
    execute(session, key)
    context, changed = session.context, deepcopy(query)
    validation = ('local-v1', .005, .03, .01, .15)
    if change == 'phase': changed.phase = 'PLACE'
    elif change == 'payload': changed.box_wdh[0] += .001
    elif change == 'acm': changed.scene.allowed_collision_matrix.default_entry_values[0] ^= True
    elif change == 'map':
        snapshot = replace(context.snapshot, map_revision=context.snapshot.map_revision+1)
        identity = replace(context.identity, map_revision=snapshot.map_revision,
            snapshot_id=hashlib.sha256(repr(snapshot.identity).encode()).hexdigest())
        context = replace(context, identity=identity, snapshot=snapshot)
    elif change == 'start': context = replace(context, start_joints=joints(.001))
    elif change == 'tool': context = replace(context, tool_identity='changed-tool')
    else: validation = (*validation[:-1], .1)
    new_key = phase_key(context, changed, validation=validation)
    assert key != new_key
    execute(session, new_key, 'new-attempt')
    assert session.counts['valid_hits'] == 0 and session.counts['actual_calls'] == 2


def test_connections_preserve_order_constraints_scene_and_exact_raw_winding():
    context, candidate, _ = context_fixture()
    a, b = joints(0.), joints(.01)
    key = connection_key(context, candidate.scenes.pick, a, b)
    assert key != connection_key(context, candidate.scenes.pick, b, a)
    assert key != connection_key(context, candidate.scenes.carry, a, b)
    assert key != connection_key(context, candidate.scenes.pick, a, (*b[:5], b[5]+6.283185307179586))
    assert key != connection_key(context, candidate.scenes.pick, a, b, constraints=('different',))


def test_guide_connection_key_cannot_become_full_scene_validity():
    from luggage_planning.joint_operation.connection_guidance import build_occupancy_guide
    from test_connection_repair import snapshot
    context, _, _ = context_fixture()
    full = snapshot()
    guide = build_occupancy_guide(full)
    assert connection_key(context, guide, joints(0.), joints(.01)) != connection_key(
        context, full, joints(0.), joints(.01))


@pytest.mark.parametrize('stop', ['deadline', 'cancel', 'changed_scene', 'end'])
def test_late_response_after_cancel_change_or_end_cannot_publish(stop):
    cancellation = SimpleNamespace(value=False)
    session, _, clock = session_fixture(cancelled=lambda: cancellation.value)
    ticket = session.begin('local_pick', 'input', 'attempt', consumer='one', producer_id='rpc')
    def backend():
        if stop == 'deadline': clock.now = session.context.deadline
        elif stop == 'cancel': cancellation.value = True
        elif stop == 'changed_scene': session.invalidate('MAP_CHANGED')
        else: session.finish()
        return WorkOutcome(ResultState.VALID, b'late', True, source_refs=('raw-late-response',))
    result = session.execute(ticket, backend).result()
    assert result.state is ResultState.INVALIDATED and result.payload is None and not session.valid
    assert result.source_refs == ('raw-late-response',)
    after = execute(session, 'another', 'another')
    assert after.state is ResultState.INVALIDATED and session.counts['actual_calls'] == 1


def test_explicit_rejection_scope_does_not_reject_other_inputs():
    session, _, _ = session_fixture()
    rejected = session.run('admission', 'specific-pose', 'attempt', consumer='one', producer_id='check',
        producer=lambda: WorkOutcome(ResultState.REJECTED, None, True, ('specific-pose',), 'COLLISION'))
    assert rejected.rejection_scope == ('specific-pose',)
    assert execute(session, 'another-pose', 'another').state is ResultState.VALID
    assert not session.counts['valid_hits']


def test_incumbent_and_dependencies_survive_failed_improvement_and_resource_exhaustion():
    session, _, _ = session_fixture()
    good = execute(session)
    plan = seal_operation_plan(replace(example_plan(), identity=session.context.identity))
    incumbent = CertifiedIncumbent(plan, (plan.certificate_id,), (1,), ('original-certificate',), (good.result_id,))
    assert session.retain_incumbent(incumbent)
    session.release('one')
    session.max_bytes = session.memory_bytes+5000
    failed = execute(session, 'large', 'large-attempt', payload=b'x'*20000)
    assert failed.state is ResultState.INCOMPLETE and failed.reason == 'SESSION_RESOURCE_LIMIT'
    assert session.incumbent is incumbent and session.results[good.result_id] is good
    assert good.result_id in session.pinned
    assert session.record()['resource_reason'] == 'SESSION_RESOURCE_LIMIT'
    assert failed.rejection_scope == ()


def test_released_unpinned_results_can_be_evicted_without_repeating_old_attempt():
    session, _, _ = session_fixture()
    payload_size = 1024*1024
    old = execute(session, payload=b'x'*payload_size)
    session.release('one')
    # Make the payload dominate representation-dependent index growth. The
    # cap is strictly below two payloads, so compression/metadata changes cannot
    # accidentally turn this into a no-eviction pass. The production cap is unchanged.
    session.max_bytes = session.memory_bytes+payload_size//4
    assert session.max_bytes < 2*payload_size
    current = execute(session, 'second', 'second-attempt', consumer='two', payload=b'y'*payload_size)
    assert current.state is ResultState.VALID and old.result_id not in session.results
    assert session.counts['evicted_results'] == 1 and not session.resource_reason
    assert session.memory_bytes <= session.max_bytes
    # Eviction was demonstrated above. Give the tombstone lookup headroom for
    # additive diagnostic rows; otherwise it can hit the independent byte cap
    # before reaching the old-attempt check. This does not relax the eviction gate.
    session.max_bytes = 256*1024*1024
    prior = execute(session)
    assert prior.state is ResultState.INCOMPLETE and 'NEW_ALLOCATION' in prior.reason
    assert session.counts['actual_calls'] == 2


def test_shared_heavy_values_count_once_and_exact_proposal_sources_merge():
    blob = b'large'*10000
    assert retained_size((blob, blob)) < 2*len(blob)
    session, candidate, _ = session_fixture()
    first = PlacementProposal('ep', Transform((.1, .2, .8), (0., 0., 0., 1.)), 'wdh', 'support', {'ep'})
    second = replace(first, proposal_id='ems', sources={'ems'},
        container_from_settled_box=Transform((.1, .2, .8), (0., 0., 0., -1.)))
    session.register_proposal(first)
    merged = session.register_proposal(second)
    assert merged.sources == {'ep', 'ems'} and len(session.proposals) == 1
    tiny_change = replace(first, container_from_settled_box=Transform((.1+1e-15, .2, .8), (0., 0., 0., 1.)))
    session.register_proposal(tiny_change)
    assert len(session.proposals) == 2
    snapshot = candidate.scenes.pick
    assert session.intern_scene(snapshot) is snapshot
    rebuilt = replace(snapshot, scene_cdr=serialize_message(deserialize_message(snapshot.scene_cdr, PlanningScene)))
    assert session.intern_scene(rebuilt) is snapshot


def test_deserialized_mesh_triangle_indices_remain_exact_checker_inputs():
    from shape_msgs.msg import MeshTriangle,Mesh
    from moveit_msgs.msg import PlanningScene,CollisionObject
    from rclpy.serialization import serialize_message,deserialize_message
    from luggage_planning.joint_operation.phase_endpoints import message_value
    import numpy as np
    scene=PlanningScene()
    scene.world.collision_objects=[CollisionObject(id='mesh',meshes=[Mesh(triangles=[
        MeshTriangle(vertex_indices=[0,1,2])])])]
    captured=deserialize_message(serialize_message(scene),PlanningScene)
    original=input_key('scene',scene)
    assert input_key('scene',captured)==original
    assert message_value(scene)==message_value(captured)
    captured.world.collision_objects[0].meshes[0].triangles[0].vertex_indices[2]=3
    assert input_key('scene',captured)!=original
    assert message_value(scene)!=message_value(captured)
    assert input_key('index',np.uint64(2**63+1))==input_key('index',2**63+1)
    assert input_key('scalar',np.float32(-0.))!=input_key('scalar',np.float32(0.))


def test_repeat_attempt_provenance_obeys_resource_limit_without_backend_retry():
    session, _, _ = session_fixture()
    execute(session, state=ResultState.INCOMPLETE)
    session.max_bytes = session.memory_bytes + 128
    ticket = session.begin('local_pick', 'check', 'attempt',
        consumer='another-consumer-' + 'x'*4096, producer_id='not-submitted')
    result = ticket.future.result()
    assert not ticket.owner and result.state is ResultState.INCOMPLETE
    assert result.reason == 'SESSION_RESOURCE_LIMIT'
    assert result.producer_request_id == 'original-rpc'
    report = session.record()
    assert report['resource_reason'] == 'SESSION_RESOURCE_LIMIT'
    assert report['counts']['actual_calls'] == 1
    assert report['peak_bytes'] >= report['retained_bytes'] > report['max_bytes']
    later = session.begin('local_pick', 'other', 'new-attempt',
        consumer='other-candidate', producer_id='never-started')
    assert not later.owner and later.future.result().reason == 'SESSION_RESOURCE_LIMIT'


def test_report_peak_covers_final_shared_trace_even_without_another_work_item():
    session, _, _ = session_fixture()
    execute(session)
    session.trace.append(('final-diagnostic', 'x'*4096))
    report = session.record()
    assert report['peak_bytes'] >= report['retained_bytes']
