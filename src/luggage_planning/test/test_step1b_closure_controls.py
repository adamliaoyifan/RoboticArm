"""Observed replacement and eviction controls, also replayable against baseline."""
from dataclasses import replace


def replacement_control():
    from test_position_batches import batch_bundle
    from test_joint_search import displaced, run
    from luggage_planning.joint_operation.position_batches import PositionBatchSource
    values = batch_bundle()
    context, candidate, clock, phases, connections, certificate, planner = values
    planner.placement_policy = 'priority'
    second = displaced(candidate, context.snapshot)
    third = replace(displaced(second, context.snapshot), candidate_id='third')
    ranks = {candidate.candidate_id: 2, second.candidate_id: 1, third.candidate_id: 0}
    # Three successive generated batches expose progressively better positions.
    # This exercises the production retention path, not a mocked retain method.
    candidates = PositionBatchSource(((c, None) for c in (candidate, second, third)),
        key=lambda row: row[0].world_from_settled_box.translation,
        score=lambda row: (ranks[row[0].candidate_id],), screen=lambda row: True,
        materialize=lambda row: row[0], clock=lambda: clock.now, deadline=context.deadline,
        cancelled=lambda: False, trace=[], batch_size=1, visit_items=1)
    result = run(values, candidates, solution_score=lambda c: (ranks[c.candidate_id],))
    incumbents = [r[1:3] for r in result.trace if r[0] == 'incumbent']
    assert result.status == 'PLAN_READY' and result.plan is not None
    assert [r[0] for r in incumbents] == [candidate.candidate_id, 'second', 'third']
    assert len(certificate.calls) >= 3
    return dict(status=result.status, incumbents=incumbents,
        final_pose=repr(result.plan.world_from_settled_box), digest=result.plan.plan_digest,
        phases=[(name, phase, kwargs['seed_indices']) for name, phase, kwargs in phases.calls],
        connections=[(list(start), list(goal), kwargs['request_id'], kwargs['deadline'])
                     for _, start, goal, kwargs in connections.calls],
        certificates=[(draft.plan_digest, c.candidate_id) for draft,c,_ in certificate.calls])


def eviction_control():
    from test_search_session import session_fixture, execute
    from test_joint_operation_contracts import example_plan
    from luggage_planning.joint_operation.contracts import seal_operation_plan
    from luggage_planning.joint_operation.search_types import CertifiedIncumbent, ResultState
    session, _, _ = session_fixture()
    pinned = execute(session, 'pinned', 'pinned-attempt', consumer='protected')
    plan = seal_operation_plan(replace(example_plan(), identity=session.context.identity))
    incumbent = CertifiedIncumbent(plan, (plan.certificate_id,), (1,), ('certificate',), (pinned.result_id,))
    assert session.retain_incumbent(incumbent)
    session.release('protected')
    old = execute(session, 'old', 'old-attempt', consumer='old-owner', payload=b'x'*20000)
    session.release('old-owner')
    before_bytes = session.memory_bytes
    session.max_bytes = before_bytes + 12000
    current = execute(session, 'current', 'current-attempt', consumer='current-owner', payload=b'y'*20000)
    assert current.state is ResultState.VALID
    assert session.counts['evicted_results'] == 1
    assert old.result_id not in session.results and pinned.result_id in session.results
    assert session.pinned == {pinned.result_id} and session.incumbent is incumbent
    assert not session.resource_reason
    # The limit test has finished. A separately headroom-bound tombstone query
    # must not execute the producer again. Diagnostic byte growth is reported.
    session.max_bytes = 256*1024*1024
    repeated = execute(session, 'old', 'old-attempt')
    assert repeated.state is ResultState.INCOMPLETE and 'NEW_ALLOCATION' in repeated.reason
    assert session.counts['actual_calls'] == 3
    return dict(behavior=dict(evicted=[old.result_id], retained=sorted(session.results),
        pinned=sorted(session.pinned), incumbent_digest=session.incumbent.plan.plan_digest,
        actual_calls=session.counts['actual_calls'], repeated_reason=repeated.reason,
        current_state=current.state.value, resource_reason=session.resource_reason),
        diagnostic_bytes=dict(before_eviction=before_bytes, after=session.memory_bytes))


def test_three_incumbents_include_two_actual_replacements():
    replacement_control()


def test_actual_eviction_preserves_pinned_and_attempt_tombstone():
    eviction_control()
