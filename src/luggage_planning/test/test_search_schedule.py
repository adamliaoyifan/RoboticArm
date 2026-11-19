"""Budget handoff and resumable rejected work through actual scheduling ports."""
from dataclasses import replace

from luggage_planning.joint_operation.search_schedule import SearchSchedule, interleave_work
from test_joint_operation_planner import ports, joints


def test_refused_work_gets_no_successful_yield_monopoly():
    visited = []
    def stream(name):
        for i in range(4):
            visited.append((name,i))
            yield None if name == 'refused' else (name,i)
    result = list(interleave_work([stream('refused'),stream('accepted')]))
    assert visited[:4] == [('refused',0),('accepted',0),('refused',1),('accepted',1)]
    assert sum(row is None for row in result) == 4


def test_floor_handoff_and_resume_without_regenerating_or_resetting_budget():
    now = [0.]
    trace = []
    owner = SearchSchedule(began=0.,planning_deadline=100.,clock=lambda:now[0],
        cancelled=lambda:False,trace=trace)
    def floor():
        yield 'floor-1'
        yield 'floor-2'
    candidates = owner.candidates([floor()],[iter(('upper',))])
    assert next(candidates) == 'floor-1'
    assert owner.active_deadline == 80.
    now[0] = 80.
    assert next(candidates) == 'upper'
    assert owner.floor_search_incomplete and owner.active_deadline == 100.
    now[0] = 90.
    assert next(candidates) == 'floor-2'
    assert list(candidates) == []
    assert not owner.floor_search_incomplete


def test_no_upper_work_keeps_full_floor_budget_and_cancel_stops():
    now = [85.]
    owner = SearchSchedule(began=0.,planning_deadline=100.,clock=lambda:now[0],
        cancelled=lambda:False,trace=[])
    assert list(owner.candidates([iter(('floor',))],[])) == ['floor']
    owner = SearchSchedule(began=0.,planning_deadline=100.,clock=lambda:0.,
        cancelled=lambda:True,trace=[])
    assert list(owner.candidates([iter(('floor',))],[iter(('upper',))])) == []


def test_expired_native_floor_slice_does_not_consume_upper_global_budget():
    identity, candidate, endpoints, connection, certifier, clock, planner = ports()
    upper = replace(candidate,candidate_id='upper')
    solve = endpoints.solve
    def delayed(value, **kwargs):
        evidence = solve(value,**kwargs)
        if value is candidate:
            clock.now = kwargs['deadline']+.001
        return replace(evidence,candidate_id=value.candidate_id)
    endpoints.solve = delayed
    result = planner.prepare(identity,joints(0.),(candidate,upper),budget_s=5.,
        candidate_deadline=lambda value:12. if value is candidate else 14.8)
    assert result.status == 'PLAN_READY' and result.plan.candidate_id == 'upper'
    assert [row[1]['deadline'] for row in endpoints.calls] == [12.,14.8]
    assert len(certifier.calls) == 1
    assert certifier.calls[0][2]['deadline'] == 15.


def test_pair_contact_groups_preserve_all_work_across_outer_placement_rounds():
    from luggage_planning.joint_operation.search_schedule import interleave_work
    def stream(slot):
        for pair in range(3):
            yield from ((slot,pair,contact,target)
                for contact in ('a','b') for target in ('boundary','interior'))
    result=list(interleave_work([stream(slot) for slot in range(4)]))
    assert len(result)==48 and len(set(result))==48
    # Associations survive, but no group monopolizes the next native slots.
    assert [row[0] for row in result[:4]] == [0, 1, 2, 3]
    for slot in range(4):
        own = [row[1:] for row in result if row[0] == slot]
        assert own == [(pair, contact, target) for pair in range(3)
                       for contact in ('a', 'b') for target in ('boundary', 'interior')]


def test_phase_handoff_suspends_associated_contacts_without_losing_branch():
    from luggage_planning.joint_operation.search_schedule import SearchSchedule
    now=[0.]
    schedule=SearchSchedule(began=0.,planning_deadline=10.,clock=lambda:now[0],
        cancelled=lambda:False,trace=[])
    def pair():
        yield 'a-boundary'
        now[0]=8.1
        yield None
        yield 'a-interior'
        yield 'b-boundary'
        yield 'b-interior'
    actual=list(schedule.candidates([pair()],[iter(['upper'])]))
    assert actual==['a-boundary','upper','a-interior','b-boundary','b-interior']
    assert not schedule.floor_search_incomplete


def test_closing_schedule_closes_retained_external_producers():
    closed = []
    def stream(name):
        try:
            yield name
            yield name
        finally:closed.append(name)
    a, b = stream('a'), stream('b')
    owner = interleave_work([a, b])
    assert next(owner) == 'a'
    assert next(owner) == 'b'
    owner.close()
    assert sorted(closed) == ['a', 'b']
