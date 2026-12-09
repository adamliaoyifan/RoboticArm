"""Behavioral checks for additive observability; no live simulator required."""
from types import SimpleNamespace

import pytest

from luggage_planning.joint_operation.preparation_profile import StageTimings
from luggage_planning.joint_operation.incremental_memory import IncrementalMemory
from luggage_planning.joint_operation.memory_accounting import AccountingDiagnostics


def test_cpu_clocks_preserve_return_exception_and_nested_wire_intervals():
    now = SimpleNamespace(wall=10., thread=2., process=4.)
    trace = []
    timing = StageTimings('fixture', trace, clock=lambda: now.wall,
                          thread_clock=lambda: now.thread,
                          process_clock=lambda: now.process, unit='candidate')
    marker = object()

    def inner():
        now.wall += 2.
        now.thread += .5
        now.process += 1.
        return marker

    def outer():
        assert timing.call('inner', inner) is marker
        now.wall += 1.
        now.thread += .25
        now.process += .5
        raise ValueError('preserved')

    with pytest.raises(ValueError, match='preserved'):
        timing.call('outer', outer)
    assert [r for r in trace if r[0] == 'timing_cpu'] == [
        ('timing_cpu', 'fixture', 'inner', 10., 12., .5, 1., 'completed', 'candidate'),
        ('timing_cpu', 'fixture', 'outer', 10., 13., .75, 1.5, 'error', 'candidate')]
    assert [r for r in trace if r[0] == 'timing_interval'] == [
        ('timing_interval', 'fixture', 'inner', 10., 12., 'completed', 'candidate'),
        ('timing_interval', 'fixture', 'outer', 10., 13., 'error', 'candidate')]
    assert [r for r in trace if r[0] == 'timing'] == [
        ('timing', 'fixture', 'inner', 2., 'completed', 'candidate'),
        ('timing', 'fixture', 'outer', 3., 'error', 'candidate')]


def test_every_accounting_scan_has_exact_interval_even_when_detail_is_unsampled():
    memory, diagnostics, trace = IncrementalMemory(), AccountingDiagnostics(), []
    roots = (('fixture', {'values': list(range(16))}),)
    for _ in range(130):
        scan = memory.measure(roots)
        assert scan['wall_s'] == scan['t_end']-scan['t_start']
        assert scan['thread_cpu_s'] >= 0 and scan['process_cpu_s'] >= 0
        diagnostics.observe(scan, 'fixture', trace, {})
    intervals = [r for r in trace if r[0] == 'accounting_interval']
    assert len(intervals) == diagnostics.data['scans'] == 130
    assert sum(r[4]-r[3] for r in intervals) == diagnostics.data['wall_s']
    assert all(a[4] <= b[3] for a, b in zip(intervals, intervals[1:]))
    assert len([r for r in trace if r[0] == 'resource_accounting']) == 2


def test_ordered_router_excludes_successful_ik_from_failed_aperture_attempt():
    from test_aperture_routing import fixture
    from luggage_planning.joint_operation.direct_dependencies import DirectDependencies
    candidate, ik, connections, router = fixture()
    connections.fail = 1
    router.clock = lambda: 0.
    direct = DirectDependencies()
    stream = router.work(candidate, (-1.5, 0., 1., 0., 0., 6.4),
                         (.2, 0., 1., 0., 0., 6.5), request_id='direct',
                         deadline=10., cancelled=lambda: False, trace=[],
                         dependency_trace=direct)
    answer, calls = None, []
    while True:
        try:
            work = stream.send(answer)
        except StopIteration as done:
            result = done.value
            break
        answer = work.function(*work.args, **work.kwargs)
        ref = 'result-'+str(len(calls))
        calls.append((ref, work.stage, answer))
        if answer.success and answer.complete:
            direct.record(answer, ref, work.stage)
    assert result.success
    refs = {ref for ref, _ in direct.refs(result)}
    assert len(calls) == 11 and len(refs) == 7
    assert refs == {ref for ref, _, _ in calls[4:]}
    assert not refs.intersection(ref for ref, _, _ in calls[:4])


def test_real_batched_certificate_has_direct_roles_and_unchanged_cumulative_refs():
    from test_position_batches import batch_bundle
    from test_joint_search import run
    result = run(batch_bundle())
    assert result.plan is not None
    rows = next(row[2] for row in result.trace if row[0] == 'adopted_direct_dependencies')
    assert len(rows) == len({row['result_ref'] for row in rows}) == 5
    assert {role for row in rows for role in row['roles']} == {
        'local_pick', 'local_place', 'align', 'connection', 'certification'}
    assert {leg for row in rows for leg in row['legs']} == {
        'pick_contact', 'pick_lift', 'align', 'carry', 'place_release',
        'place_retreat', 'whole_plan'}


def test_shared_witness_is_once_and_unused_atlas_seed_is_excluded():
    from luggage_planning.joint_operation.direct_dependencies import DirectDependencies
    direct = DirectDependencies()
    direct.branches['pick'] = (('shared', 'local_pick'),)
    direct.branches['place'] = (('shared', 'local_place'), ('used-atlas', 'atlas_ik'))
    direct.seeds['unused'] = (('unused-atlas', 'atlas_ik'),)
    values = [object() for _ in range(3)]
    for value, role in zip(values, ('align', 'connection', 'certification')):
        direct.record(value, role, role)
    rows = direct.adopted(SimpleNamespace(branch_id='pick'),
                          SimpleNamespace(branch_id='place'), *values)
    assert len(rows) == 5
    assert 'unused-atlas' not in {row['result_ref'] for row in rows}
    shared = next(row for row in rows if row['result_ref'] == 'shared')
    assert shared['roles'] == ['local_pick', 'local_place']
    assert shared['legs'] == ['pick_contact', 'pick_lift', 'place_release', 'place_retreat']


def test_phase_uses_selected_native_seed_index_for_atlas_provenance():
    from luggage_planning.joint_operation.joint_candidate_work import CandidateCursor, CandidateWorkflow
    from luggage_planning.joint_operation.search_types import ResultState
    candidate = SimpleNamespace(place_entry_seeds=(
        SimpleNamespace(joints=(0.,)*6), SimpleNamespace(joints=(1.,)*6)))
    cursor = CandidateCursor(candidate, (), 0)
    cursor.direct.seeds[(0.,)*6] = (('unused-atlas', 'atlas_ik'),)
    cursor.direct.seeds[(1.,)*6] = (('selected-atlas', 'atlas_ik'),)
    workflow = object.__new__(CandidateWorkflow)
    workflow.phases = SimpleNamespace(solve_phase=lambda: None)
    workflow.identity = SimpleNamespace(request_id='fixture')
    workflow.schedule = SimpleNamespace(deadline=100.)
    workflow.cancelled = lambda: False
    workflow.trace = []
    stream = workflow._phase(cursor, 'PLACE')
    next(stream)
    result = SimpleNamespace(result_id='local-place', state=ResultState.VALID,
        payload=SimpleNamespace(processed_seed_indices=(0, 1), complete=True,
            branches=(SimpleNamespace(incoming=((0.,)*6, (1.,)*6), outgoing=((1.,)*6, (2.,)*6), seed_indices=(1,)),)))
    cursor.direct.record(result, 'local-place', 'local_place')
    with pytest.raises(StopIteration) as done:
        stream.send(result)
    branch, = done.value.value
    assert cursor.direct.branches[branch.branch_id] == (
        ('local-place', 'local_place'), ('selected-atlas', 'atlas_ik'))
